//! L2 Viewer renderer: the 3D window (winit + wgpu), and the lidar session behind it.
//!
//! Spawned by the UI process (`l2-viewer`). Reads one JSON command per line on stdin and
//! writes one JSON event per line on stdout (see the `l2-ipc` crate); logs go to stderr.
//! Exits when stdin reaches EOF (the UI went away) or when the window is closed.
//!
//! It can also run on its own for testing:
//!
//! ```text
//! cargo run -p l2-viewer-renderer
//! load_demo
//! {"cmd":"display","settings":{"color_field":"intensity","point_size":3,"show_grid":true,"show_axes":true,"show_trajectory":true}}
//! ```

mod camera;
mod gpu;
mod session;

use camera::OrbitCamera;
use gpu::{DrawParams, Gpu};
use l2_ipc::{Command, DisplaySettings, Event};
use lidar_kit::cloud::color_ranges;
use lidar_kit::{BoundingBox, LidarPoint};
use session::{DisplayUpdate, Session};
use std::io::{BufRead, Write};
use std::sync::Arc;
use std::time::{Duration, Instant};
use winit::application::ApplicationHandler;
use winit::dpi::{LogicalPosition, LogicalSize, PhysicalPosition};
use winit::event::{ElementState, KeyEvent, MouseButton, MouseScrollDelta, WindowEvent};
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop, EventLoopProxy};
use winit::keyboard::{Key, ModifiersState};
use winit::window::{Window, WindowId};

/// Clouds bigger than this are uploaded in interleaved order, so that any prefix is an even
/// subsample (the smallest interactive point budget the UI offers).
const INTERLEAVE_ABOVE: usize = l2_ipc::POINT_BUDGET_RANGE.0 as usize;
const INTERACTION_SETTLE: Duration = Duration::from_millis(250);
const TICK_INTERVAL: Duration = Duration::from_millis(100);
/// Live window uploads per second.
const LIVE_UPLOAD_INTERVAL: Duration = Duration::from_millis(66);

enum UserEvent {
    Command(Command),
    StdinClosed,
}

#[derive(Default, Clone, Copy)]
struct InitialGeometry {
    position: Option<(f64, f64)>,
    size: Option<(f64, f64)>,
}

struct App {
    gpu: Option<Gpu>,
    window: Option<Arc<Window>>,
    geometry: InitialGeometry,
    session: Session,
    /// Commands that arrived before the window was up.
    pending: Vec<Command>,

    camera: OrbitCamera,
    settings: DisplaySettings,
    color_ranges: [(f32, f32); 3],
    /// The static cloud being shown, in its original order (for bounds / reset view).
    static_points: Arc<Vec<LidarPoint>>,

    live_points: Vec<LidarPoint>,
    live_seen_revision: u64,
    last_live_upload: Instant,
    live_fit_pending: bool,
    live_last_recolor: Option<Instant>,

    cursor: Option<PhysicalPosition<f64>>,
    left_down: bool,
    pan_down: bool,
    modifiers: ModifiersState,
    last_click: Option<(Instant, PhysicalPosition<f64>)>,
    last_interaction: Instant,
    drawn_with_budget: bool,

    needs_redraw: bool,
    next_tick: Instant,
    title: String,
}

impl App {
    fn new(session: Session, geometry: InitialGeometry) -> Self {
        let now = Instant::now();
        Self {
            gpu: None,
            window: None,
            geometry,
            session,
            pending: Vec::new(),
            camera: OrbitCamera::default(),
            settings: DisplaySettings::default(),
            color_ranges: [(0.0, 1.0); 3],
            static_points: Arc::new(Vec::new()),
            live_points: Vec::new(),
            live_seen_revision: u64::MAX,
            last_live_upload: now,
            live_fit_pending: false,
            live_last_recolor: None,
            cursor: None,
            left_down: false,
            pan_down: false,
            modifiers: ModifiersState::empty(),
            last_click: None,
            last_interaction: now - Duration::from_secs(10),
            drawn_with_budget: false,
            needs_redraw: true,
            next_tick: now,
            title: String::new(),
        }
    }

    fn handle_command(&mut self, cmd: Command, event_loop: &ActiveEventLoop) {
        if self.gpu.is_none() && !matches!(cmd, Command::Quit) {
            self.pending.push(cmd);
            return;
        }
        match cmd {
            Command::Connect { lidar_ip, lidar_port, local_port } => {
                self.session.connect(&lidar_ip, lidar_port, local_port)
            }
            Command::Disconnect => self.session.disconnect(),
            Command::StartMotor => self.session.start_motor(),
            Command::StopMotor => self.session.stop_motor(),
            Command::SetWorkMode { mode } => self.session.set_work_mode(mode),
            Command::StartScan { mode, duration, use_imu, lidar_inertial } => {
                self.session.start_scan(mode, duration, use_imu, lidar_inertial)
            }
            Command::FinishScan => self.session.finish_scan(),
            Command::SetSource { source } => self.session.set_source(source),
            Command::Display { settings } => {
                self.session.set_levelling(settings.level_with_gravity);
                self.settings = settings;
            }
            Command::RangeFilter { min, max } => self.session.set_range_filter(min, max),
            Command::SetFilters { settings } => self.session.set_filters(settings),
            Command::ShowFiltered { on } => self.session.show_filtered(on),
            Command::ResetView => self.reset_view(),
            Command::LoadDemo => self.session.load_demo(),
            Command::OpenPly { path } => self.session.open_ply(path),
            Command::ExportPly { path } => self.session.export_ply(path),
            Command::ExportTrajectory { path } => self.session.export_trajectory(path),
            Command::StartRecording { path } => self.session.start_recording(path),
            Command::StopRecording => self.session.stop_recording(),
            Command::Raise => {
                if let Some(w) = &self.window {
                    w.set_minimized(false);
                    w.focus_window();
                }
            }
            Command::Quit => {
                event_loop.exit();
                return;
            }
        }
        // Run a tick right away so the UI reflects the command promptly.
        self.next_tick = Instant::now();
        self.needs_redraw = true;
    }

    /// Applies what the session wants shown.
    fn apply_display_updates(&mut self) {
        let Some(gpu) = self.gpu.as_mut() else { return };
        if let Some(update) = self.session.take_display_update() {
            match update {
                DisplayUpdate::Static { points, fit, recolor } => {
                    gpu.showing_live = false;
                    if points.len() > INTERLEAVE_ABOVE {
                        gpu.set_static_points(&interleaved(&points));
                    } else {
                        gpu.set_static_points(&points);
                    }
                    if recolor {
                        self.color_ranges = color_ranges(&points);
                    }
                    if fit {
                        if let Some(b) = BoundingBox::of(&points) {
                            self.camera.fit(b.center(), b.radius());
                        }
                    }
                    self.static_points = points;
                }
                DisplayUpdate::Live { fit } => {
                    gpu.showing_live = true;
                    self.live_seen_revision = u64::MAX;
                    self.live_fit_pending = fit;
                    self.live_last_recolor = None;
                    self.last_live_upload = Instant::now() - LIVE_UPLOAD_INTERVAL;
                    self.static_points = Arc::new(Vec::new());
                }
            }
            self.needs_redraw = true;
        }
        if let Some(path) = self.session.take_path_update() {
            gpu.set_path(&path);
            self.needs_redraw = true;
        }
    }

    /// Live window: copy the capture buffer to the GPU at a capped rate.
    fn poll_live(&mut self, now: Instant) {
        let Some(gpu) = self.gpu.as_mut() else { return };
        if !gpu.showing_live || now - self.last_live_upload < LIVE_UPLOAD_INTERVAL {
            return;
        }
        let capture = self.session.capture.clone();
        if capture.live_revision() == self.live_seen_revision {
            return;
        }
        self.last_live_upload = now;
        self.live_seen_revision = capture.copy_live(&mut self.live_points);
        gpu.set_live_points(&self.live_points, capture.live_capacity());
        let n = self.live_points.len();
        self.session.set_displayed_points(n);
        self.needs_redraw = true;

        let fit_now = self.live_fit_pending && n > 20_000;
        if fit_now || self.live_last_recolor.is_none_or(|t| now - t > Duration::from_secs(2)) {
            self.live_last_recolor = Some(now);
            self.color_ranges = color_ranges(&self.live_points);
        }
        if fit_now {
            if let Some(b) = BoundingBox::of(&self.live_points) {
                self.camera.fit(b.center(), b.radius());
            }
            self.live_fit_pending = false;
        }
    }

    /// Frames the whole cloud, keeping the viewing direction.
    fn reset_view(&mut self) {
        let showing_live = self.gpu.as_ref().is_some_and(|g| g.showing_live);
        let points: &[LidarPoint] = if showing_live { &self.live_points } else { &self.static_points };
        let (yaw, pitch) = (self.camera.yaw, self.camera.pitch);
        self.camera = OrbitCamera::default();
        if let Some(b) = BoundingBox::of(points) {
            self.camera.yaw = yaw;
            self.camera.pitch = pitch;
            self.camera.fit(b.center(), b.radius());
        }
        self.needs_redraw = true;
    }

    fn note_interaction(&mut self) {
        self.last_interaction = Instant::now();
        self.needs_redraw = true;
    }

    fn render(&mut self) {
        let Some(gpu) = self.gpu.as_mut() else { return };
        let scale = self.window.as_ref().map_or(1.0, |w| w.scale_factor()) as f32;
        let aspect = gpu.size.width as f32 / gpu.size.height.max(1) as f32;
        let mvp = self.camera.projection_matrix(aspect) * self.camera.view_matrix();
        // Level of detail: thin out big clouds while the camera moves, then draw everything
        // again once the interaction stops.
        let interacting = self.last_interaction.elapsed() < INTERACTION_SETTLE;
        let (lo, hi) = l2_ipc::POINT_BUDGET_RANGE;
        let budget = self.settings.interactive_point_budget.clamp(lo, hi) as usize;
        let point_budget =
            (self.settings.limit_points_while_moving && interacting && gpu.static_count() > budget).then_some(budget);
        self.drawn_with_budget = point_budget.is_some();
        let field = self.settings.color_field;
        gpu.render(&DrawParams {
            mvp,
            point_size_px: self.settings.point_size * scale,
            color_field: field as u32,
            range: self.color_ranges[field as usize],
            show_grid: self.settings.show_grid,
            show_axes: self.settings.show_axes,
            show_path: self.settings.show_trajectory,
            point_budget,
        });
    }

    fn update_title(&mut self) {
        let state = self.session.engine_state();
        let title = format!("L2 Viewer — {} · {} points", state.title, thousands(state.displayed_points));
        if title != self.title {
            if let Some(w) = &self.window {
                w.set_title(&title);
            }
            self.title = title;
        }
    }

    fn view_height(&self) -> f32 {
        self.window.as_ref().map_or(1.0, |w| {
            let s = w.inner_size();
            (s.height as f64 / w.scale_factor()) as f32
        })
    }
}

impl ApplicationHandler<UserEvent> for App {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.window.is_some() {
            return; // resumed can fire more than once
        }
        let mut attributes = Window::default_attributes().with_title("L2 Viewer — 3D");
        let (w, h) = self.geometry.size.unwrap_or((1000.0, 720.0));
        attributes =
            attributes.with_inner_size(LogicalSize::new(w, h)).with_min_inner_size(LogicalSize::new(320.0, 240.0));
        if let Some((x, y)) = self.geometry.position {
            attributes = attributes.with_position(LogicalPosition::new(x, y));
        }
        let window = match event_loop.create_window(attributes) {
            Ok(w) => Arc::new(w),
            Err(e) => {
                emit(Event::Error { title: "Could not open the 3D window".into(), message: e.to_string() });
                event_loop.exit();
                return;
            }
        };
        match pollster::block_on(Gpu::new(event_loop.owned_display_handle(), window.clone())) {
            Ok(gpu) => {
                emit(Event::Ready { adapter: gpu.adapter_name.clone(), backend: gpu.backend.clone() });
                self.gpu = Some(gpu);
            }
            Err(e) => {
                log::error!("{e}");
                emit(Event::Error { title: "GPU initialisation failed".into(), message: e });
                event_loop.exit();
                return;
            }
        }
        self.window = Some(window);

        // Apply anything the UI sent while we were starting up.
        for cmd in std::mem::take(&mut self.pending) {
            self.handle_command(cmd, event_loop);
        }
        self.needs_redraw = true;
    }

    fn user_event(&mut self, event_loop: &ActiveEventLoop, event: UserEvent) {
        match event {
            UserEvent::Command(cmd) => self.handle_command(cmd, event_loop),
            UserEvent::StdinClosed => event_loop.exit(),
        }
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _id: WindowId, event: WindowEvent) {
        if self.gpu.is_none() {
            return;
        }
        let scale = self.window.as_ref().map_or(1.0, |w| w.scale_factor());
        match event {
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::Resized(size) => {
                if let Some(gpu) = self.gpu.as_mut() {
                    gpu.resize(size);
                }
                self.needs_redraw = true;
            }
            WindowEvent::ScaleFactorChanged { .. } => self.needs_redraw = true,
            WindowEvent::RedrawRequested => self.render(),
            WindowEvent::ModifiersChanged(m) => self.modifiers = m.state(),
            WindowEvent::MouseInput { state, button, .. } => {
                let pressed = state == ElementState::Pressed;
                match button {
                    MouseButton::Left => {
                        self.left_down = pressed;
                        if pressed {
                            // Double-click frames the whole cloud.
                            let now = Instant::now();
                            if let (Some((t, p)), Some(c)) = (self.last_click, self.cursor) {
                                let near = (p.x - c.x).abs() < 5.0 * scale && (p.y - c.y).abs() < 5.0 * scale;
                                if now - t < Duration::from_millis(350) && near {
                                    self.reset_view();
                                    self.last_click = None;
                                    return;
                                }
                            }
                            self.last_click = self.cursor.map(|c| (now, c));
                        }
                    }
                    MouseButton::Right | MouseButton::Middle => self.pan_down = pressed,
                    _ => {}
                }
            }
            WindowEvent::CursorLeft { .. } => self.cursor = None,
            WindowEvent::CursorMoved { position, .. } => {
                if let Some(last) = self.cursor {
                    let dx = ((position.x - last.x) / scale) as f32;
                    let dy = ((position.y - last.y) / scale) as f32;
                    let pan_modifier = self.modifiers.alt_key() || self.modifiers.shift_key();
                    if self.pan_down || (self.left_down && pan_modifier) {
                        let h = self.view_height();
                        self.camera.pan(dx, dy, h);
                        self.note_interaction();
                    } else if self.left_down {
                        self.camera.orbit(dx, dy);
                        self.note_interaction();
                    }
                }
                self.cursor = Some(position);
            }
            WindowEvent::MouseWheel { delta, .. } => {
                let (dx, dy, precise) = match delta {
                    MouseScrollDelta::LineDelta(x, y) => (x, y, false),
                    MouseScrollDelta::PixelDelta(p) => ((p.x / scale) as f32, (p.y / scale) as f32, true),
                };
                if self.modifiers.shift_key() && precise {
                    // Shift + two-finger scroll pans.
                    let h = self.view_height();
                    self.camera.pan(-dx, -dy, h);
                } else {
                    let step = if precise { dy * 0.01 } else { dy * 0.1 };
                    self.camera.zoom((-step).exp());
                }
                self.note_interaction();
            }
            WindowEvent::PinchGesture { delta, .. } => {
                self.camera.zoom(1.0 / (1.0 + delta as f32).max(0.1));
                self.note_interaction();
            }
            WindowEvent::KeyboardInput {
                event: KeyEvent { logical_key: Key::Character(c), state: ElementState::Pressed, .. },
                ..
            } if matches!(c.as_str(), "f" | "F" | "r" | "R") => self.reset_view(),
            WindowEvent::KeyboardInput {
                event: KeyEvent { logical_key: Key::Character(c), state: ElementState::Pressed, repeat: false, .. },
                ..
            } if matches!(c.as_str(), "c" | "C") => {
                // Flip between the original scan and its filtered version.
                self.session.toggle_filtered();
                self.next_tick = Instant::now();
                self.needs_redraw = true;
            }
            _ => {}
        }
    }

    fn about_to_wait(&mut self, event_loop: &ActiveEventLoop) {
        let now = Instant::now();
        if now >= self.next_tick {
            self.session.tick();
            self.next_tick = now + TICK_INTERVAL;
        }
        self.apply_display_updates();
        self.poll_live(now);
        self.session.publish();
        self.update_title();

        let settled = self.last_interaction.elapsed() >= INTERACTION_SETTLE;
        if self.drawn_with_budget && settled {
            self.needs_redraw = true; // draw everything again
        }
        if self.needs_redraw {
            self.needs_redraw = false;
            if let Some(w) = &self.window {
                w.request_redraw();
            }
        }

        // Sleep until the next thing that needs doing.
        let mut wake: Option<Instant> = None;
        let mut at = |t: Instant| wake = Some(wake.map_or(t, |w| w.min(t)));
        if self.session.is_active() {
            at(self.next_tick);
            if self.gpu.as_ref().is_some_and(|g| g.showing_live) {
                at(self.last_live_upload + LIVE_UPLOAD_INTERVAL);
            }
        }
        if self.drawn_with_budget && !settled {
            at(self.last_interaction + INTERACTION_SETTLE);
        }
        event_loop.set_control_flow(match wake {
            Some(t) => ControlFlow::WaitUntil(t.max(now + Duration::from_millis(1))),
            None => ControlFlow::Wait,
        });
    }
}

/// Reorders a big cloud so that every prefix is an even subsample: points are grouped by
/// index modulo 16, groups in bit-reversed order. Drawing the first N/k points then shows
/// roughly every k-th point, which is what the level-of-detail pass relies on.
fn interleaved(points: &[LidarPoint]) -> Vec<LidarPoint> {
    const ORDER: [usize; 16] = [0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15];
    let mut out = Vec::with_capacity(points.len());
    for r in ORDER {
        out.extend(points.iter().skip(r).step_by(16).copied());
    }
    out
}

fn thousands(n: usize) -> String {
    let s = n.to_string();
    let mut out = String::with_capacity(s.len() + s.len() / 3);
    for (i, c) in s.chars().enumerate() {
        if i > 0 && (s.len() - i).is_multiple_of(3) {
            out.push(',');
        }
        out.push(c);
    }
    out
}

/// Writes one event line to stdout (the UI process reads it).
fn emit(event: Event) {
    let mut out = std::io::stdout().lock();
    let _ = writeln!(out, "{}", event.to_line());
    let _ = out.flush();
}

fn parse_args() -> InitialGeometry {
    let mut g = InitialGeometry::default();
    let mut args = std::env::args().skip(1);
    let pair = |s: Option<String>| -> Option<(f64, f64)> {
        let s = s?;
        let (a, b) = s.split_once([',', 'x'])?;
        Some((a.trim().parse().ok()?, b.trim().parse().ok()?))
    };
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--position" => g.position = pair(args.next()),
            "--size" => g.size = pair(args.next()),
            "-h" | "--help" => {
                eprintln!("usage: l2-viewer-renderer [--position X,Y] [--size WxH]   (logical pixels)");
                std::process::exit(0);
            }
            other => log::warn!("ignoring unknown argument {other}"),
        }
    }
    g
}

fn spawn_stdin_bridge(proxy: EventLoopProxy<UserEvent>) {
    std::thread::Builder::new()
        .name("stdin commands".into())
        .spawn(move || {
            let stdin = std::io::stdin();
            for line in stdin.lock().lines() {
                let Ok(line) = line else { break };
                if line.trim().is_empty() {
                    continue;
                }
                match Command::parse(&line) {
                    Ok(cmd) => {
                        if proxy.send_event(UserEvent::Command(cmd)).is_err() {
                            return;
                        }
                    }
                    Err(e) => log::warn!("ignoring command {line:?}: {e}"),
                }
            }
            // stdin hit EOF: the UI process is gone, so shut down.
            let _ = proxy.send_event(UserEvent::StdinClosed);
        })
        .expect("spawn stdin thread");
}

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("warn")).init();
    let geometry = parse_args();

    let event_loop = match EventLoop::<UserEvent>::with_user_event().build() {
        Ok(l) => l,
        Err(e) => {
            emit(Event::Error { title: "Could not start the 3D window".into(), message: e.to_string() });
            std::process::exit(1);
        }
    };
    spawn_stdin_bridge(event_loop.create_proxy());

    // Points never touch the UI process; it only receives state snapshots.
    let session = Session::new(emit);
    let mut app = App::new(session, geometry);
    event_loop.set_control_flow(ControlFlow::Wait);
    if let Err(e) = event_loop.run_app(&mut app) {
        log::error!("event loop error: {e}");
    }
    // Stop the receive thread cleanly.
    app.session.disconnect();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interleaving_is_a_permutation_with_even_prefixes() {
        let pts: Vec<LidarPoint> = (0..1000).map(|i| LidarPoint::new(i as f32, 0.0, 0.0, 0.0)).collect();
        let out = interleaved(&pts);
        let mut xs: Vec<i32> = out.iter().map(|p| p.x as i32).collect();
        // The first 1/16 is every 16th point.
        assert!(xs[..63].iter().all(|x| x % 16 == 0));
        // The first half is every other point.
        assert!(xs[..500].iter().all(|x| x % 2 == 0));
        xs.sort();
        assert_eq!(xs, (0..1000).collect::<Vec<_>>());
    }

    #[test]
    fn thousands_separators() {
        assert_eq!(thousands(0), "0");
        assert_eq!(thousands(999), "999");
        assert_eq!(thousands(1000), "1,000");
        assert_eq!(thousands(1234567), "1,234,567");
    }
}
