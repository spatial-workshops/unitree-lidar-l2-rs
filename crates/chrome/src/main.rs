//! L2 Viewer — capture and view point clouds from the Unitree L2 4D LiDAR.
//!
//! This is the controls window (GPUI). It spawns the 3D window, `l2-viewer-renderer`
//! (winit + wgpu), as a child process and drives it over a JSON line protocol on its stdin;
//! the renderer reports its state back on stdout. See the `l2-ipc` crate.
//!
//! Why two processes? On macOS both GPUI (AppKit) and winit need the main thread, so their
//! event loops cannot share one process.

mod prefs;
mod renderer_process;
mod widgets;

use futures::StreamExt;
use gpui::{
    actions, canvas, div, prelude::*, px, size, App, Application, Bounds, Context, FocusHandle, KeyBinding,
    KeyDownEvent, Menu, MenuItem, MouseButton, MouseDownEvent, MouseMoveEvent, PathPromptOptions, Pixels, Point,
    SharedString, Window, WindowBounds, WindowOptions,
};
use l2_ipc::{
    Command, ConnectionState, DisplaySettings, DisplaySource, EngineState, Event, HandheldInfo, ScanMode,
    POINT_BUDGET_RANGE,
};
use lidar_kit::{ColorField, FilterReport, FilterSettings, WorkMode};
use prefs::Prefs;
use renderer_process::{Incoming, RendererProcess};
use std::cell::Cell;
use std::path::PathBuf;
use std::rc::Rc;
use widgets::*;

actions!(
    l2_viewer,
    [Quit, OpenPly, ExportPly, ToggleConnection, StartScan, ResetView, LoadDemo, Show3dWindow, NextField, PrevField]
);

const SIDEBAR_WIDTH: f32 = 340.;
const POINT_SIZE_RANGE: (f32, f32) = (1., 8.);

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Field {
    LidarIp = 0,
    LidarPort = 1,
    LocalPort = 2,
    RangeMin = 3,
    RangeMax = 4,
    MinIntensity = 5,
}

impl Field {
    fn accepts(self, c: char) -> bool {
        match self {
            Field::LidarIp | Field::RangeMin | Field::RangeMax | Field::MinIntensity => c.is_ascii_digit() || c == '.',
            Field::LidarPort | Field::LocalPort => c.is_ascii_digit(),
        }
    }
    fn max_len(self) -> usize {
        match self {
            Field::LidarIp => 15,
            Field::LidarPort | Field::LocalPort => 5,
            Field::RangeMin | Field::RangeMax => 6,
            Field::MinIntensity => 5,
        }
    }
}

struct TextField {
    text: String,
    focus: FocusHandle,
}

enum RendererStatus {
    Starting,
    Running { adapter: String, backend: String },
    Exited(String),
}

/// Where to place the 3D window: optional position and size, in logical pixels.
type RendererGeometry = (Option<(f32, f32)>, Option<(f32, f32)>);

struct Controls {
    focus: FocusHandle,
    prefs: Prefs,
    fields: Vec<TextField>,
    engine: EngineState,
    renderer: Option<RendererProcess>,
    renderer_status: RendererStatus,
    /// Bumped on every respawn, so events from an old renderer are ignored.
    renderer_generation: u64,
    renderer_geometry: RendererGeometry,
    error: Option<(String, String)>,
    notice: Option<String>,
    slider_bounds: [Rc<Cell<Bounds<Pixels>>>; 2],
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Slider {
    PointSize = 0,
    PointBudget = 1,
}

impl Controls {
    fn new(window: &mut Window, cx: &mut Context<Self>, geometry: RendererGeometry) -> Self {
        let prefs = Prefs::load();
        let texts = [
            prefs.lidar_ip.clone(),
            prefs.lidar_port.to_string(),
            prefs.local_port.to_string(),
            format_range(prefs.range_min),
            format_range(prefs.range_max),
            format_range(prefs.filters.min_intensity),
        ];
        let fields = texts
            .into_iter()
            .enumerate()
            .map(|(i, text)| TextField { text, focus: cx.focus_handle().tab_index(i as isize + 1).tab_stop(true) })
            .collect();
        let focus = cx.focus_handle();
        window.focus(&focus);

        let mut this = Self {
            focus,
            prefs,
            fields,
            engine: EngineState { title: "Live".into(), status_text: "Not connected".into(), ..Default::default() },
            renderer: None,
            renderer_status: RendererStatus::Starting,
            renderer_generation: 0,
            renderer_geometry: geometry,
            error: None,
            notice: None,
            slider_bounds: Default::default(),
        };
        this.start_renderer(cx);
        this
    }

    // --- Renderer process ---

    fn start_renderer(&mut self, cx: &mut Context<Self>) {
        self.renderer = None;
        self.renderer_generation += 1;
        let generation = self.renderer_generation;
        self.renderer_status = RendererStatus::Starting;
        let (position, size) = self.renderer_geometry;
        match RendererProcess::spawn(position, size) {
            Ok((process, mut events)) => {
                self.renderer = Some(process);
                // Push the current settings so the renderer matches the UI from the start.
                self.send(Command::Display { settings: self.prefs.display });
                self.send(Command::RangeFilter { min: self.prefs.range_min, max: self.prefs.range_max });
                self.send(Command::SetFilters { settings: self.prefs.filters });
                cx.spawn(async move |this, cx| {
                    while let Some(incoming) = events.next().await {
                        let done = incoming.is_none();
                        let alive = this
                            .update(cx, |this, cx| {
                                if this.renderer_generation == generation {
                                    this.on_renderer_event(incoming, cx);
                                }
                            })
                            .is_ok();
                        if done || !alive {
                            break;
                        }
                    }
                })
                .detach();
            }
            Err(message) => self.renderer_status = RendererStatus::Exited(message),
        }
        cx.notify();
    }

    fn on_renderer_event(&mut self, incoming: Incoming, cx: &mut Context<Self>) {
        match incoming {
            Some(Event::Ready { adapter, backend }) => {
                self.renderer_status = RendererStatus::Running { adapter, backend }
            }
            Some(Event::State(state)) => self.engine = *state,
            Some(Event::Notice { message }) => self.notice = Some(message),
            Some(Event::Error { title, message }) => self.error = Some((title, message)),
            None => {
                self.renderer = None;
                if !matches!(self.renderer_status, RendererStatus::Exited(_)) {
                    self.renderer_status = RendererStatus::Exited("The 3D window was closed.".into());
                }
                let title = std::mem::take(&mut self.engine.title);
                self.engine = EngineState { title, status_text: "Not connected".into(), ..Default::default() };
            }
        }
        cx.notify();
    }

    fn send(&mut self, command: Command) {
        let failed = match self.renderer.as_mut() {
            Some(r) => r.send(&command).is_err(),
            None => true,
        };
        if failed {
            self.notice = Some("The 3D window is not running — click Reopen 3D window.".into());
        }
    }

    fn renderer_running(&self) -> bool {
        self.renderer.is_some()
    }

    // --- Actions ---

    fn is_connected(&self) -> bool {
        matches!(self.engine.connection, ConnectionState::WaitingForData | ConnectionState::Streaming)
    }

    fn toggle_connection(&mut self, cx: &mut Context<Self>) {
        if self.is_connected() {
            self.send(Command::Disconnect);
        } else {
            self.connect(cx);
        }
    }

    fn connect(&mut self, cx: &mut Context<Self>) {
        let ip = self.field(Field::LidarIp).trim().to_string();
        let (Ok(lidar_port), Ok(local_port)) =
            (self.field(Field::LidarPort).parse::<u16>(), self.field(Field::LocalPort).parse::<u16>())
        else {
            self.error = Some(("Invalid port".into(), "Ports must be numbers between 1 and 65535.".into()));
            cx.notify();
            return;
        };
        self.prefs.lidar_ip = ip.clone();
        self.prefs.lidar_port = lidar_port;
        self.prefs.local_port = local_port;
        self.prefs.save();
        self.error = None;
        self.send(Command::Connect { lidar_ip: ip, lidar_port, local_port });
    }

    fn start_scan(&mut self) {
        if self.engine.connection != ConnectionState::Streaming || self.engine.scanning || self.engine.finishing {
            return;
        }
        let (mode, duration, use_imu) =
            (self.prefs.scan_mode, self.prefs.scan_duration(), self.prefs.handheld_uses_imu);
        let lidar_inertial = self.prefs.lidar_inertial;
        self.send(Command::StartScan { mode, duration, use_imu, lidar_inertial });
    }

    fn set_scan_mode(&mut self, mode: ScanMode) {
        self.prefs.scan_mode = mode;
        self.prefs.save();
    }

    fn set_display(&mut self, f: impl FnOnce(&mut DisplaySettings)) {
        f(&mut self.prefs.display);
        self.prefs.save();
        self.send(Command::Display { settings: self.prefs.display });
    }

    fn set_filters(&mut self, f: impl FnOnce(&mut FilterSettings)) {
        f(&mut self.prefs.filters);
        self.prefs.save();
        self.send(Command::SetFilters { settings: self.prefs.filters });
    }

    fn open_ply(&mut self, cx: &mut Context<Self>) {
        let rx = cx.prompt_for_paths(PathPromptOptions {
            files: true,
            directories: false,
            multiple: false,
            prompt: Some("Open".into()),
        });
        cx.spawn(async move |this, cx| {
            let result = rx.await;
            this.update(cx, |this, cx| {
                match result {
                    Ok(Ok(Some(paths))) => {
                        if let Some(path) = paths.into_iter().next() {
                            this.remember_directory(&path);
                            this.send(Command::OpenPly { path });
                        }
                    }
                    Ok(Err(e)) => this.error = Some(("Could not show the file picker".into(), e.to_string())),
                    _ => {}
                }
                cx.notify();
            })
            .ok();
        })
        .detach();
    }

    fn export(&mut self, trajectory: bool, cx: &mut Context<Self>) {
        let Some(scan) = &self.engine.scan else { return };
        if trajectory && !scan.has_trajectory {
            return;
        }
        let (name, ext) = if trajectory {
            (format!("{}-trajectory.csv", scan.file_stem), "csv")
        } else if scan.showing_filtered {
            (format!("{}-filtered.ply", scan.file_stem), "ply")
        } else {
            (format!("{}.ply", scan.file_stem), "ply")
        };
        let directory = self
            .prefs
            .last_directory
            .clone()
            .filter(|d| d.is_dir())
            .or_else(dirs::document_dir)
            .or_else(dirs::home_dir)
            .unwrap_or_else(|| PathBuf::from("."));
        let rx = cx.prompt_for_new_path(&directory, Some(&name));
        cx.spawn(async move |this, cx| {
            let result = rx.await;
            this.update(cx, |this, cx| {
                match result {
                    Ok(Ok(Some(mut path))) => {
                        if path.extension().is_none() {
                            path.set_extension(ext);
                        }
                        this.remember_directory(&path);
                        this.send(if trajectory {
                            Command::ExportTrajectory { path }
                        } else {
                            Command::ExportPly { path }
                        });
                    }
                    Ok(Err(e)) => this.error = Some(("Could not show the save dialog".into(), e.to_string())),
                    _ => {}
                }
                cx.notify();
            })
            .ok();
        })
        .detach();
    }

    fn record_raw(&mut self, cx: &mut Context<Self>) {
        let name = format!("L2-{}.l2raw", chrono::Local::now().format("%Y%m%d-%H%M%S"));
        let directory = self
            .prefs
            .last_directory
            .clone()
            .filter(|d| d.is_dir())
            .or_else(dirs::document_dir)
            .or_else(dirs::home_dir)
            .unwrap_or_else(|| PathBuf::from("."));
        let rx = cx.prompt_for_new_path(&directory, Some(&name));
        cx.spawn(async move |this, cx| {
            let result = rx.await;
            this.update(cx, |this, cx| {
                match result {
                    Ok(Ok(Some(mut path))) => {
                        if path.extension().is_none() {
                            path.set_extension("l2raw");
                        }
                        this.remember_directory(&path);
                        this.send(Command::StartRecording { path });
                    }
                    Ok(Err(e)) => this.error = Some(("Could not show the save dialog".into(), e.to_string())),
                    _ => {}
                }
                cx.notify();
            })
            .ok();
        })
        .detach();
    }

    fn remember_directory(&mut self, path: &std::path::Path) {
        if let Some(dir) = path.parent() {
            self.prefs.last_directory = Some(dir.to_path_buf());
            self.prefs.save();
        }
    }

    // --- Text fields ---

    fn field(&self, f: Field) -> &str {
        &self.fields[f as usize].text
    }

    fn field_disabled(&self, f: Field) -> bool {
        matches!(f, Field::LidarIp | Field::LidarPort | Field::LocalPort) && self.is_connected()
    }

    fn on_field_key(&mut self, f: Field, event: &KeyDownEvent, window: &mut Window, cx: &mut Context<Self>) {
        if self.field_disabled(f) {
            return;
        }
        let ks = &event.keystroke;
        let text = &mut self.fields[f as usize].text;
        let mut changed = false;
        match ks.key.as_str() {
            "backspace" => changed = text.pop().is_some(),
            "enter" | "escape" => {
                window.focus(&self.focus);
                let connection_field = matches!(f, Field::LidarIp | Field::LidarPort | Field::LocalPort);
                if connection_field && ks.key == "enter" && !self.is_connected() {
                    self.connect(cx);
                }
            }
            "v" if ks.modifiers.secondary() => {
                if let Some(paste) = cx.read_from_clipboard().and_then(|c| c.text()) {
                    for c in paste.trim().chars().filter(|c| f.accepts(*c)) {
                        if text.len() < f.max_len() {
                            text.push(c);
                            changed = true;
                        }
                    }
                }
            }
            _ if !ks.modifiers.secondary() && !ks.modifiers.control => {
                if let Some(chars) = &ks.key_char {
                    for c in chars.chars().filter(|c| f.accepts(*c)) {
                        if text.len() < f.max_len() {
                            text.push(c);
                            changed = true;
                        }
                    }
                }
            }
            _ => return,
        }
        cx.stop_propagation();
        if changed {
            self.on_field_changed(f);
        }
        cx.notify();
    }

    fn on_field_changed(&mut self, f: Field) {
        match f {
            Field::LidarIp | Field::LidarPort | Field::LocalPort => {
                self.prefs.lidar_ip = self.field(Field::LidarIp).to_string();
                if let Ok(p) = self.field(Field::LidarPort).parse() {
                    self.prefs.lidar_port = p;
                }
                if let Ok(p) = self.field(Field::LocalPort).parse() {
                    self.prefs.local_port = p;
                }
                self.prefs.save();
            }
            Field::RangeMin | Field::RangeMax => {
                let (Ok(min), Ok(max)) =
                    (self.field(Field::RangeMin).parse::<f32>(), self.field(Field::RangeMax).parse::<f32>())
                else {
                    return;
                };
                if min >= 0.0 && max > min {
                    self.prefs.range_min = min;
                    self.prefs.range_max = max;
                    self.prefs.save();
                    self.send(Command::RangeFilter { min, max });
                }
            }
            Field::MinIntensity => {
                let text = self.field(Field::MinIntensity);
                let value = if text.is_empty() { Ok(0.0) } else { text.parse::<f32>() };
                if let Ok(v) = value.map(|v| v.clamp(0.0, 255.0)) {
                    if v != self.prefs.filters.min_intensity {
                        self.set_filters(|f| f.min_intensity = v);
                    }
                }
            }
        }
    }

    fn text_field(&self, f: Field, width: Pixels, window: &Window, cx: &Context<Self>) -> impl IntoElement {
        let field = &self.fields[f as usize];
        let disabled = self.field_disabled(f);
        let focused = !disabled && field.focus.is_focused(window);
        div()
            .id(("field", f as usize))
            .track_focus(&field.focus)
            .w(width)
            .h(px(24.))
            .px_2()
            .flex()
            .items_center()
            .overflow_hidden()
            .rounded_md()
            .border_1()
            .border_color(color(if focused { ACCENT } else { BORDER }))
            .bg(color(FIELD_BG))
            .text_sm()
            .text_color(color(TEXT))
            .when(disabled, |d| d.opacity(0.5))
            .when(!disabled, |d| d.cursor(gpui::CursorStyle::IBeam))
            .on_click(cx.listener(move |this, _, window, _| {
                if !this.field_disabled(f) {
                    window.focus(&this.fields[f as usize].focus);
                }
            }))
            .on_key_down(
                cx.listener(move |this, event: &KeyDownEvent, window, cx| this.on_field_key(f, event, window, cx)),
            )
            .child(field.text.clone())
            .when(focused, |d| d.child(div().ml(px(1.)).w(px(1.)).h(px(14.)).bg(color(TEXT))))
    }

    // --- Sliders ---

    /// Moves slider `which` to the pointer's x position.
    fn set_slider_at(&mut self, which: Slider, x: Pixels) {
        let b = self.slider_bounds[which as usize].get();
        let width = f32::from(b.size.width);
        if width <= 0.0 {
            return;
        }
        let t = ((f32::from(x) - f32::from(b.origin.x)) / width).clamp(0.0, 1.0);
        match which {
            Slider::PointSize => {
                let (lo, hi) = POINT_SIZE_RANGE;
                let value = ((lo + t * (hi - lo)) * 2.0).round() / 2.0; // half-pixel steps
                if value != self.prefs.display.point_size {
                    self.set_display(|d| d.point_size = value);
                }
            }
            Slider::PointBudget => {
                let (lo, hi) = POINT_BUDGET_RANGE;
                let millions = (lo as f32 + t * (hi - lo) as f32) / 1e6;
                let value = ((millions * 2.0).round() / 2.0 * 1e6) as u32; // 0.5 M steps
                if value != self.prefs.display.interactive_point_budget {
                    self.set_display(|d| d.interactive_point_budget = value);
                }
            }
        }
    }

    /// A horizontal slider at fraction `t` (0…1) of its track.
    fn slider(&self, which: Slider, t: f32, disabled: bool, cx: &Context<Self>) -> impl IntoElement {
        let bounds = self.slider_bounds[which as usize].clone();
        let t = t.clamp(0.0, 1.0);
        div()
            .id(("slider", which as usize))
            .relative()
            .flex_1()
            .h(px(20.))
            .child(canvas(move |b, _, _| bounds.set(b), |_, _, _, _| {}).absolute().size_full())
            .child(div().absolute().top(px(8.5)).h(px(3.)).w_full().rounded_full().bg(color(FIELD_BG)))
            .child(div().absolute().top(px(8.5)).h(px(3.)).w(gpui::relative(t)).rounded_full().bg(color(ACCENT)))
            .child(
                div()
                    .absolute()
                    .top(px(3.))
                    .left(gpui::relative(t))
                    .ml(px(-7.))
                    .size(px(14.))
                    .rounded_full()
                    .bg(color(0xf2f2f2))
                    .border_1()
                    .border_color(color(0x77777d)),
            )
            .when(disabled, |d| d.opacity(0.4))
            .when(!disabled, |d| {
                d.cursor(gpui::CursorStyle::PointingHand)
                    .on_mouse_down(
                        MouseButton::Left,
                        cx.listener(move |this, e: &MouseDownEvent, _, cx| {
                            this.set_slider_at(which, e.position.x);
                            cx.notify();
                        }),
                    )
                    .on_mouse_move(cx.listener(move |this, e: &MouseMoveEvent, _, cx| {
                        if e.pressed_button == Some(MouseButton::Left) {
                            this.set_slider_at(which, e.position.x);
                            cx.notify();
                        }
                    }))
            })
    }

    // --- Sections ---

    fn view_section(&self, cx: &Context<Self>) -> impl IntoElement {
        let e = &self.engine;
        let running = self.renderer_running();
        section("View").child(
            card()
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(segmented(
                            "source",
                            &[(DisplaySource::Live, "Live"), (DisplaySource::Scan, "Scan")],
                            e.source,
                            !running,
                            cx,
                            |this: &mut Self, source, cx| {
                                this.send(Command::SetSource { source });
                                cx.notify();
                            },
                        ))
                        .child(button("reset-view", "Reset View", ButtonStyle::Normal, !running, cx, |this, _, _| {
                            this.send(Command::ResetView)
                        })),
                )
                .child(labeled(
                    SharedString::from(e.title.clone()),
                    value_text(format!("{} points", thousands(e.displayed_points))),
                ))
                .child(caption("Drag: orbit · Right/⌥/⇧-drag: pan · Scroll/pinch: zoom · F or double-click: frame")),
        )
    }

    fn connection_section(&self, window: &Window, cx: &Context<Self>) -> impl IntoElement {
        let e = &self.engine;
        let connected = self.is_connected();
        let dot = match e.connection {
            ConnectionState::Streaming => GREEN,
            ConnectionState::WaitingForData => ORANGE,
            ConnectionState::Failed => RED,
            ConnectionState::Disconnected => GRAY,
        };
        section("Connection").child(
            card()
                .child(labeled("Lidar IP", self.text_field(Field::LidarIp, px(150.), window, cx)))
                .child(labeled("Lidar port", self.text_field(Field::LidarPort, px(80.), window, cx)))
                .child(labeled("Local port", self.text_field(Field::LocalPort, px(80.), window, cx)))
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(status_dot(dot))
                        .child(div().flex_1().text_sm().text_color(color(SECONDARY)).child(e.status_text.clone()))
                        .child(if connected {
                            button("disconnect", "Disconnect", ButtonStyle::Normal, false, cx, |this, _, _| {
                                this.send(Command::Disconnect)
                            })
                        } else {
                            button(
                                "connect",
                                "Connect",
                                ButtonStyle::Primary,
                                !self.renderer_running(),
                                cx,
                                |this, _, cx| this.connect(cx),
                            )
                        }),
                )
                .when(e.connection == ConnectionState::WaitingForData, |d| {
                    d.child(caption(
                        "Checklist: lidar powered (12 V) and spinning · Ethernet cable connected · this computer's \
                         Ethernet adapter set to 192.168.1.2 / 255.255.255.0 · on macOS, L2 Viewer allowed under \
                         System Settings › Privacy & Security › Local Network.",
                    ))
                }),
        )
    }

    fn device_section(&self, cx: &Context<Self>) -> impl IntoElement {
        let d = &self.engine.device;
        let p = &self.prefs;
        let live = self.is_connected();
        let scanning = self.engine.scanning || self.engine.finishing;
        let dash = || "—".to_string();
        section("Device").child(
            card()
                .child(labeled("Firmware", value_text(d.firmware.clone().unwrap_or_else(dash))))
                .child(labeled("Packets / s", value_text(if live { d.packets_per_second.to_string() } else { dash() })))
                .child(labeled(
                    "Points / s",
                    value_text(if live { thousands(d.points_per_second as usize) } else { dash() }),
                ))
                .when_some(d.apd_temperature, |c, t| {
                    c.child(labeled("APD temperature", value_text(format!("{t:.1} °C"))))
                })
                .when_some(d.imu_temperature, |c, t| {
                    c.child(labeled("IMU temperature", value_text(format!("{t:.1} °C"))))
                })
                .when_some(d.dirty_index, |c, v| c.child(labeled("Dirty index", value_text(format!("{v:.3}")))))
                .child(labeled("IMU samples / s", value_text(if live { d.imu_per_second.to_string() } else { dash() })))
                .when_some(d.acceleration, |c, a| {
                    c.child(labeled("Accel (m/s²)", value_text(format!("{:.2}, {:.2}, {:.2}", a[0], a[1], a[2]))))
                })
                .when(live && d.imu_missing, |c| {
                    c.child(status_line(
                        ORANGE,
                        "No IMU data: the lidar's IMU is switched off, so handheld scans can only use \
                         lidar-only tracking. Tick Send IMU data below and click Apply to Lidar.",
                    ))
                })
                .child(
                    div()
                        .flex()
                        .gap_2()
                        .child(button("start-motor", "Start motor", ButtonStyle::Normal, !live, cx, |this, _, _| {
                            this.send(Command::StartMotor)
                        }))
                        .child(button("stop-motor", "Stop motor", ButtonStyle::Normal, !live, cx, |this, _, _| {
                            this.send(Command::StopMotor)
                        })),
                )
                .child(divider())
                .child(caption("Lidar settings (stored on the lidar; applying restarts it)"))
                .child(checkbox("wm-imu", "Send IMU data", p.lidar_imu, false, cx, |this: &mut Self, cx| {
                    this.prefs.lidar_imu = !this.prefs.lidar_imu;
                    this.prefs.save();
                    cx.notify();
                }))
                .child(checkbox(
                    "wm-fov",
                    "Wide field of view (192°)",
                    p.lidar_wide_fov,
                    false,
                    cx,
                    |this: &mut Self, cx| {
                        this.prefs.lidar_wide_fov = !this.prefs.lidar_wide_fov;
                        this.prefs.save();
                        cx.notify();
                    },
                ))
                .child(checkbox(
                    "wm-spin",
                    "Spin up on power-on",
                    p.lidar_spin_on_power_up,
                    false,
                    cx,
                    |this: &mut Self, cx| {
                        this.prefs.lidar_spin_on_power_up = !this.prefs.lidar_spin_on_power_up;
                        this.prefs.save();
                        cx.notify();
                    },
                ))
                .child(div().flex().child(button(
                    "wm-apply",
                    "Apply to Lidar",
                    ButtonStyle::Normal,
                    !live || scanning,
                    cx,
                    |this, _, _| {
                        let mode = WorkMode::new(
                            this.prefs.lidar_wide_fov,
                            this.prefs.lidar_imu,
                            this.prefs.lidar_spin_on_power_up,
                        );
                        this.send(Command::SetWorkMode { mode: mode.0 })
                    },
                ))),
        )
    }

    fn scan_section(&self, cx: &Context<Self>) -> impl IntoElement {
        let e = &self.engine;
        let busy = e.scanning || e.finishing;
        let mode = if busy { e.scan_mode } else { self.prefs.scan_mode };
        let durations: &[(f64, &'static str)] = match mode {
            ScanMode::Static => &[(5., "5 s"), (10., "10 s"), (20., "20 s"), (30., "30 s"), (60., "60 s")],
            ScanMode::Handheld => &[(30., "30 s"), (60., "1 min"), (120., "2 min"), (300., "5 min")],
        };

        let mut body =
            card()
                .child(labeled(
                    "Mode",
                    div().w(px(180.)).flex().child(segmented(
                        "scan-mode",
                        &[(ScanMode::Static, "Static"), (ScanMode::Handheld, "Handheld")],
                        mode,
                        busy,
                        cx,
                        |this: &mut Self, m, cx| {
                            this.set_scan_mode(m);
                            cx.notify();
                        },
                    )),
                ))
                .child(div().flex().flex_col().gap_1().child(caption("Duration")).child(div().flex().child(
                    segmented("duration", durations, self.prefs.scan_duration(), busy, cx, |this: &mut Self, d, cx| {
                        match this.prefs.scan_mode {
                            ScanMode::Static => this.prefs.static_duration = d,
                            ScanMode::Handheld => this.prefs.handheld_duration = d,
                        }
                        this.prefs.save();
                        cx.notify();
                    }),
                )));
        if mode == ScanMode::Handheld {
            body = body.child(checkbox(
                "use-imu",
                "Use IMU (recommended)",
                self.prefs.handheld_uses_imu,
                busy,
                cx,
                |this: &mut Self, cx| {
                    this.prefs.handheld_uses_imu = !this.prefs.handheld_uses_imu;
                    this.prefs.save();
                    cx.notify();
                },
            ));
            body = body.child(checkbox(
                "lidar-inertial",
                "Lidar-inertial tracking (experimental)",
                self.prefs.lidar_inertial && self.prefs.handheld_uses_imu,
                busy || !self.prefs.handheld_uses_imu,
                cx,
                |this: &mut Self, cx| {
                    this.prefs.lidar_inertial = !this.prefs.lidar_inertial;
                    this.prefs.save();
                    cx.notify();
                },
            ));
        }

        if e.scanning {
            body = body
                .child(
                    div()
                        .flex()
                        .flex_col()
                        .gap_1()
                        .child(value_text(format!("Scanning… {} points", thousands(e.scan_point_count))))
                        .child(progress_bar(e.scan_progress)),
                )
                .when_some(e.handheld.as_ref().filter(|_| e.scan_mode == ScanMode::Handheld), |b, h| {
                    b.child(handheld_status(h, e.device.imu_missing))
                })
                .child(button(
                    "finish",
                    if e.scan_mode == ScanMode::Handheld { "Finish" } else { "Stop Early" },
                    ButtonStyle::Normal,
                    false,
                    cx,
                    |this, _, _| this.send(Command::FinishScan),
                ));
        } else if e.finishing {
            body = body.child(
                div().flex().flex_col().gap_1().child(value_text("Processing remaining frames…")).child(busy_bar()),
            );
        } else {
            body = body
                .child(button(
                    "start-scan",
                    if mode == ScanMode::Handheld { "Start Handheld Scan" } else { "Start Scan" },
                    ButtonStyle::Primary,
                    e.connection != ConnectionState::Streaming,
                    cx,
                    |this, _, _| this.start_scan(),
                ))
                .child(caption(match mode {
                    ScanMode::Static => {
                        "Keep the lidar still. The L2's non-repetitive scan pattern fills in detail the longer you scan."
                    }
                    ScanMode::Handheld => {
                        "Hold the lidar still for the first second (it measures gravity and gyro bias), then walk \
                         slowly. Avoid fast spins and featureless spaces like long blank corridors."
                    }
                }));
        }

        if let Some(scan) = e.scan.as_ref().filter(|_| !e.scanning) {
            body = body
                .child(divider())
                .child(labeled("Last scan", value_text(format!("{} points", thousands(scan.point_count)))))
                .when_some(scan.path_length, |b, len| {
                    b.child(labeled("Path length", value_text(format!("{len:.1} m"))))
                })
                .when(scan.has_trajectory && scan.frames_degraded > 0, |b| {
                    b.child(labeled(
                        "Frames not registered",
                        value_text(format!("{} of {}", scan.frames_degraded, scan.frames_processed)),
                    ))
                })
                .child(
                    div()
                        .flex()
                        .flex_wrap()
                        .gap_2()
                        .child(button(
                            "export-ply",
                            if scan.showing_filtered { "Export Filtered PLY…" } else { "Export PLY…" },
                            ButtonStyle::Normal,
                            scan.showing_filtered && scan.filtering,
                            cx,
                            |this, _, cx| this.export(false, cx),
                        ))
                        .when(scan.has_trajectory, |d| {
                            d.child(button(
                                "export-csv",
                                "Export Trajectory CSV…",
                                ButtonStyle::Normal,
                                false,
                                cx,
                                |this, _, cx| this.export(true, cx),
                            ))
                        }),
                );
        }
        section("Scan").child(body)
    }

    fn filters_section(&self, window: &Window, cx: &Context<Self>) -> impl IntoElement {
        let f = self.prefs.filters;
        let scan = self.engine.scan.as_ref().filter(|_| !self.engine.scanning && !self.engine.finishing);
        let can_compare = scan.is_some() && f.any();
        let showing_filtered = scan.is_some_and(|s| s.showing_filtered);

        let mut body =
            card().child(div().flex().flex_col().gap_1().child(caption("Show")).child(div().flex().child(segmented(
                "compare",
                &[(false, "Original"), (true, "Filtered")],
                showing_filtered,
                !can_compare || !self.renderer_running(),
                cx,
                |this: &mut Self, on, cx| {
                    if on && this.engine.source != DisplaySource::Scan {
                        this.send(Command::SetSource { source: DisplaySource::Scan });
                    }
                    this.send(Command::ShowFiltered { on });
                    cx.notify();
                },
            ))));
        if let Some(scan) = scan {
            if scan.filtering {
                body = body.child(div().flex().flex_col().gap_1().child(caption("Filtering…")).child(busy_bar()));
            } else if let (Some(n), Some(r)) = (scan.filtered_point_count, &scan.filter_report) {
                body = body.child(caption(filter_summary(scan.point_count, n, r)));
            }
        }

        body = body
            .child(divider())
            .child(checkbox("f-strays", "Drop stray points", f.drop_strays, false, cx, |this: &mut Self, cx| {
                this.set_filters(|f| f.drop_strays = !f.drop_strays);
                cx.notify();
            }))
            .when(f.drop_strays, |b| {
                b.child(labeled(
                    "Weaker than intensity",
                    div()
                        .flex()
                        .items_center()
                        .gap_1()
                        .child(self.text_field(Field::MinIntensity, px(52.), window, cx))
                        .child(div().text_xs().text_color(color(SECONDARY)).child("0 = keep")),
                ))
                .child(caption(
                    "Removes points with fewer than 3 others within 5 cm (more at long range): edge \
                     ghosts, dust, reflections.",
                ))
            })
            .child(checkbox(
                "f-close",
                "Prefer close measurements",
                f.prefer_close,
                false,
                cx,
                |this: &mut Self, cx| {
                    this.set_filters(|f| f.prefer_close = !f.prefer_close);
                    cx.notify();
                },
            ))
            .when(f.prefer_close, |b| {
                b.child(caption(
                    "Where a spot was measured more than once, keeps only the views from closest and most \
                     head-on. Most useful for handheld scans.",
                ))
                .when(scan.is_some_and(|s| !s.has_viewpoints), |b| {
                    b.child(status_line(
                        ORANGE,
                        "This cloud doesn't record where the lidar was (files don't), so this filter is skipped.",
                    ))
                })
            })
            .child(checkbox("f-smooth", "Surface smoothing", f.smooth, false, cx, |this: &mut Self, cx| {
                this.set_filters(|f| f.smooth = !f.smooth);
                cx.notify();
            }))
            .when(f.smooth, |b| {
                b.child(labeled(
                    "Neighbourhood",
                    div().w(px(170.)).flex().child(segmented(
                        "smooth-radius",
                        &[(0.03f32, "3 cm"), (0.05, "5 cm"), (0.1, "10 cm")],
                        f.smooth_radius,
                        false,
                        cx,
                        |this: &mut Self, r, cx| {
                            this.set_filters(|f| f.smooth_radius = r);
                            cx.notify();
                        },
                    )),
                ))
                .child(caption(
                    "Moves points onto the surface fitted to their neighbours: walls, floors and edges get \
                     much sharper; small or rounded objects are left as captured. Thin parts (a table top's \
                     two faces) can merge. Use a bigger neighbourhood for sparse scans.",
                ))
            })
            .child(checkbox("f-voxel", "Voxel averaging", f.voxel, false, cx, |this: &mut Self, cx| {
                this.set_filters(|f| f.voxel = !f.voxel);
                cx.notify();
            }))
            .when(f.voxel, |b| {
                b.child(labeled(
                    "Cell size",
                    div().w(px(170.)).flex().child(segmented(
                        "voxel-size",
                        &[(0.01f32, "1 cm"), (0.02, "2 cm"), (0.05, "5 cm")],
                        f.voxel_size,
                        false,
                        cx,
                        |this: &mut Self, v, cx| {
                            this.set_filters(|f| f.voxel_size = v);
                            cx.notify();
                        },
                    )),
                ))
                .child(caption(
                    "One averaged point per cell: an even density and a much smaller file. Run it after \
                     smoothing; on its own it removes little noise.",
                ))
            })
            .child(divider())
            .child(caption(
                "Filters never change the scan. Press C in the 3D window to flip between original and \
                 filtered; Export saves the one shown.",
            ));
        section("Clean-up filters").child(body)
    }

    fn display_section(&self, window: &Window, cx: &Context<Self>) -> impl IntoElement {
        let d = self.prefs.display;
        section("Display").child(
            card()
                .child(div().flex().flex_col().gap_1().child(caption("Colour by")).child(div().flex().child(
                    segmented(
                        "color-field",
                        &[
                            (ColorField::Height, ColorField::Height.title()),
                            (ColorField::Distance, ColorField::Distance.title()),
                            (ColorField::Intensity, ColorField::Intensity.title()),
                        ],
                        d.color_field,
                        false,
                        cx,
                        |this: &mut Self, f, cx| {
                            this.set_display(|d| d.color_field = f);
                            cx.notify();
                        },
                    ),
                )))
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_3()
                        .child(div().text_sm().text_color(color(SECONDARY)).child("Point size"))
                        .child(self.slider(
                            Slider::PointSize,
                            (d.point_size - POINT_SIZE_RANGE.0) / (POINT_SIZE_RANGE.1 - POINT_SIZE_RANGE.0),
                            false,
                            cx,
                        ))
                        .child(
                            div().w(px(28.)).text_sm().text_color(color(TEXT)).child(format!("{:.1}", d.point_size)),
                        ),
                )
                .child(checkbox(
                    "budget",
                    "Fewer points while moving the view",
                    d.limit_points_while_moving,
                    false,
                    cx,
                    |this: &mut Self, cx| {
                        this.set_display(|d| d.limit_points_while_moving = !d.limit_points_while_moving);
                        cx.notify();
                    },
                ))
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_3()
                        .child(div().text_sm().text_color(color(SECONDARY)).child("At most"))
                        .child(self.slider(
                            Slider::PointBudget,
                            (d.interactive_point_budget as f32 - POINT_BUDGET_RANGE.0 as f32)
                                / (POINT_BUDGET_RANGE.1 - POINT_BUDGET_RANGE.0) as f32,
                            !d.limit_points_while_moving,
                            cx,
                        ))
                        .child(
                            div()
                                .w(px(44.))
                                .flex_none()
                                .whitespace_nowrap()
                                .text_sm()
                                .text_color(color(TEXT))
                                .when(!d.limit_points_while_moving, |d| d.opacity(0.4))
                                .child(format!("{:.1} M", d.interactive_point_budget as f32 / 1e6)),
                        ),
                )
                .child(caption(
                    "While you orbit, pan or zoom, bigger clouds draw an even subset so the view stays \
                     smooth; the full cloud returns when you stop. Turn off to always draw every point.",
                ))
                .child(checkbox("grid", "Ground grid (1 m)", d.show_grid, false, cx, |this: &mut Self, cx| {
                    this.set_display(|d| d.show_grid = !d.show_grid);
                    cx.notify();
                }))
                .child(checkbox(
                    "axes",
                    "Axes (X red, Y green, Z blue)",
                    d.show_axes,
                    false,
                    cx,
                    |this: &mut Self, cx| {
                        this.set_display(|d| d.show_axes = !d.show_axes);
                        cx.notify();
                    },
                ))
                .child(checkbox(
                    "level",
                    "Level with gravity (IMU)",
                    d.level_with_gravity,
                    false,
                    cx,
                    |this: &mut Self, cx| {
                        this.set_display(|d| d.level_with_gravity = !d.level_with_gravity);
                        cx.notify();
                    },
                ))
                .child(checkbox(
                    "path",
                    "Sensor path (handheld)",
                    d.show_trajectory,
                    false,
                    cx,
                    |this: &mut Self, cx| {
                        this.set_display(|d| d.show_trajectory = !d.show_trajectory);
                        cx.notify();
                    },
                ))
                .child(labeled(
                    "Range filter",
                    div()
                        .flex()
                        .items_center()
                        .gap_1()
                        .child(self.text_field(Field::RangeMin, px(52.), window, cx))
                        .child(div().text_sm().text_color(color(SECONDARY)).child("–"))
                        .child(self.text_field(Field::RangeMax, px(52.), window, cx))
                        .child(div().text_sm().text_color(color(SECONDARY)).child("m")),
                )),
        )
    }

    fn files_section(&self, cx: &Context<Self>) -> impl IntoElement {
        let running = self.renderer_running();
        let mut body = card().child(
            div()
                .flex()
                .flex_wrap()
                .gap_2()
                .child(button("open-ply", "Open PLY…", ButtonStyle::Normal, !running, cx, |this, _, cx| {
                    this.open_ply(cx)
                }))
                .child(button("demo", "Load Demo Cloud", ButtonStyle::Normal, !running, cx, |this, _, _| {
                    this.send(Command::LoadDemo)
                })),
        );
        body = body.child(divider());
        if let Some(rec) = &self.engine.recording {
            body = body
                .child(status_line(
                    RED,
                    format!("● Recording {} · {} s · {:.1} MB", rec.file_name, rec.seconds, rec.megabytes),
                ))
                .child(div().flex().child(button(
                    "stop-recording",
                    "Stop Recording",
                    ButtonStyle::Normal,
                    false,
                    cx,
                    |this, _, _| this.send(Command::StopRecording),
                )));
        } else {
            body = body
                .child(div().flex().child(button(
                    "record-raw",
                    "Record Raw Data…",
                    ButtonStyle::Normal,
                    !running || !self.is_connected(),
                    cx,
                    |this, _, cx| this.record_raw(cx),
                )))
                .child(caption(
                    "Saves the lidar's raw packets (.l2raw, about 15 MB per minute) so a session can be replayed with l2sim or reprocessed with l2replay.",
                ));
        }
        section("Files").child(body)
    }

    fn renderer_footer(&self, cx: &Context<Self>) -> impl IntoElement {
        let mut footer = div().flex().flex_col().gap_1();
        match &self.renderer_status {
            RendererStatus::Starting => footer = footer.child(caption("Starting the 3D window…")),
            RendererStatus::Running { adapter, backend } => {
                footer = footer.child(caption(format!("GPU: {adapter} ({backend})")));
            }
            RendererStatus::Exited(message) => {
                footer = footer.child(banner(
                    ORANGE,
                    [
                        div().text_sm().text_color(color(TEXT)).child(message.clone()).into_any_element(),
                        div()
                            .flex()
                            .child(button(
                                "reopen",
                                "Reopen 3D window",
                                ButtonStyle::Primary,
                                false,
                                cx,
                                |this, _, cx| this.start_renderer(cx),
                            ))
                            .into_any_element(),
                    ],
                ))
            }
        }
        footer
    }
}

fn handheld_status(h: &HandheldInfo, no_imu: bool) -> impl IntoElement {
    let mut col = div().flex().flex_col().gap_0p5();
    if h.initializing {
        col = col.child(status_line(ORANGE, "✋ Hold still — calibrating…"));
    } else if h.lost {
        col = col.child(status_line(ORANGE, "● Tracking lost — no points are being added")).child(caption(
            "Walk back to a spot that's already in the scan and hold the lidar steady for a moment; \
                 tracking resumes when it recognises the surroundings. Avoid knocks and sudden jerks.",
        ));
    } else {
        col = col
            .child(status_line(GREEN, "● Tracking"))
            .child(caption(format!("{:.1} m travelled · {} frames", h.distance_travelled, h.frames_processed)))
            .child(caption(format!(
                "{} matches · {} iterations · residual {:.1} cm",
                h.last_correspondences,
                h.last_iterations,
                h.last_rmse * 100.0
            )));
        if h.frames_degraded > 0 {
            col = col.child(status_line(
                ORANGE,
                format!("{} frames could not be registered — slow down", h.frames_degraded),
            ));
        }
        if h.tilted && !h.initializing {
            col = col.child(status_line(
                SECONDARY,
                "Tip: the lidar is on its side. Holding it upright (dome up) lets it see the whole \
                 room on every sweep, which tracks noticeably better.",
            ));
        }
        if h.started_moving {
            col = col.child(status_line(
                ORANGE,
                "The scanner was moving when the scan started; hold it still for a second at the start for the sharpest result",
            ));
        }
        if !h.imu_in_sync {
            col = col.child(status_line(
                ORANGE,
                if no_imu {
                    "The lidar sends no IMU data; using lidar-only tracking (see Device › Lidar settings)"
                } else {
                    "IMU timestamps don't match the point data; using lidar-only tracking"
                },
            ));
        }
    }
    col
}

impl Render for Controls {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let error = self.error.clone();
        let notice = self.notice.clone();
        let busy = self.engine.busy.clone();
        div()
            .id("root")
            .track_focus(&self.focus)
            .key_context("Controls")
            .on_action(cx.listener(|this, _: &OpenPly, _, cx| this.open_ply(cx)))
            .on_action(cx.listener(|this, _: &ExportPly, _, cx| this.export(false, cx)))
            .on_action(cx.listener(|this, _: &ToggleConnection, _, cx| this.toggle_connection(cx)))
            .on_action(cx.listener(|this, _: &StartScan, _, _| this.start_scan()))
            .on_action(cx.listener(|this, _: &ResetView, _, _| this.send(Command::ResetView)))
            .on_action(cx.listener(|this, _: &LoadDemo, _, _| this.send(Command::LoadDemo)))
            .on_action(cx.listener(|this, _: &Show3dWindow, _, cx| {
                if this.renderer_running() {
                    this.send(Command::Raise);
                } else {
                    this.start_renderer(cx);
                }
            }))
            .on_action(cx.listener(|_, _: &NextField, window, _| window.focus_next()))
            .on_action(cx.listener(|_, _: &PrevField, window, _| window.focus_prev()))
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(|this, _, window, cx| {
                    // Clicking outside a text field ends editing.
                    window.focus(&this.focus);
                    cx.notify();
                }),
            )
            .size_full()
            .overflow_y_scroll()
            .bg(color(BG))
            .text_color(color(TEXT))
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_4()
                    .p_3()
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .justify_between()
                            .child(div().text_lg().font_weight(gpui::FontWeight::SEMIBOLD).child("L2 Viewer"))
                            .child(caption("Unitree L2 4D LiDAR")),
                    )
                    .when_some(error, |d, (title, message)| {
                        d.child(banner(
                            RED,
                            [
                                div()
                                    .flex()
                                    .justify_between()
                                    .child(div().text_sm().font_weight(gpui::FontWeight::SEMIBOLD).child(title))
                                    .child(
                                        div()
                                            .id("dismiss-error")
                                            .cursor(gpui::CursorStyle::PointingHand)
                                            .text_color(color(SECONDARY))
                                            .child("✕")
                                            .on_click(cx.listener(|this, _, _, cx| {
                                                this.error = None;
                                                cx.notify();
                                            })),
                                    )
                                    .into_any_element(),
                                div().text_xs().child(message).into_any_element(),
                            ],
                        ))
                    })
                    .when_some(busy, |d, label| {
                        d.child(div().flex().flex_col().gap_1().child(caption(label)).child(busy_bar()))
                    })
                    .child(self.view_section(cx))
                    .child(self.connection_section(window, cx))
                    .child(self.device_section(cx))
                    .child(self.scan_section(cx))
                    .child(self.filters_section(window, cx))
                    .child(self.display_section(window, cx))
                    .child(self.files_section(cx))
                    .when_some(notice, |d, n| d.child(status_line(YELLOW, n)))
                    .child(self.renderer_footer(cx)),
            )
    }
}

/// "1,234,567 points (−42%) · 627 strays · 995,223 seen better up close · 1.3 s"
fn filter_summary(original: usize, filtered: usize, r: &FilterReport) -> String {
    let change = if original > 0 { (filtered as f64 / original as f64 - 1.0) * 100.0 } else { 0.0 };
    let mut parts = vec![format!("{} points ({change:+.0}%)", thousands(filtered))];
    if r.weak_removed > 0 {
        parts.push(format!("{} weak", thousands(r.weak_removed)));
    }
    if r.strays_removed > 0 {
        parts.push(format!("{} strays", thousands(r.strays_removed)));
    }
    if r.far_removed > 0 {
        parts.push(format!("{} seen better up close", thousands(r.far_removed)));
    }
    if r.smoothed > 0 {
        parts.push(format!("{} smoothed", thousands(r.smoothed)));
    }
    parts.push(format!("{:.1} s", r.seconds));
    let mut s = parts.join(" · ");
    if r.intensity_skipped {
        s += ". Intensity cutoff not applied: it would remove most points (is the lidar's grayscale output off?)";
    }
    s
}

fn format_range(v: f32) -> String {
    let s = format!("{v:.2}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() {
        "0".into()
    } else {
        s.to_string()
    }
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

fn quit(_: &Quit, cx: &mut App) {
    cx.quit();
}

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("warn")).init();
    Application::new().run(|cx: &mut App| {
        cx.on_action(quit);
        cx.bind_keys([
            KeyBinding::new("secondary-q", Quit, None),
            KeyBinding::new("secondary-o", OpenPly, None),
            KeyBinding::new("secondary-e", ExportPly, None),
            KeyBinding::new("secondary-k", ToggleConnection, None),
            KeyBinding::new("secondary-shift-s", StartScan, None),
            KeyBinding::new("secondary-0", ResetView, None),
            KeyBinding::new("secondary-3", Show3dWindow, None),
            KeyBinding::new("tab", NextField, None),
            KeyBinding::new("shift-tab", PrevField, None),
        ]);
        cx.set_menus(vec![
            Menu { name: "L2 Viewer".into(), items: vec![MenuItem::action("Quit L2 Viewer", Quit)] },
            Menu {
                name: "File".into(),
                items: vec![
                    MenuItem::action("Open PLY…", OpenPly),
                    MenuItem::action("Export Scan as PLY…", ExportPly),
                    MenuItem::separator(),
                    MenuItem::action("Load Demo Cloud", LoadDemo),
                ],
            },
            Menu {
                name: "Lidar".into(),
                items: vec![
                    MenuItem::action("Connect / Disconnect", ToggleConnection),
                    MenuItem::action("Start Scan", StartScan),
                    MenuItem::separator(),
                    MenuItem::action("Reset View", ResetView),
                    MenuItem::action("Show 3D Window", Show3dWindow),
                ],
            },
        ]);

        // Sidebar on the left, the 3D window to its right (window managers that place
        // windows themselves, e.g. on Wayland, may ignore the positions).
        let display = cx.primary_display().map(|d| d.bounds());
        let (origin, avail) = match display {
            Some(b) => (b.origin, b.size),
            None => (Point::default(), size(px(1440.), px(900.))),
        };
        let margin = 24.0f32;
        let height = (f32::from(avail.height) - 2.0 * margin - 40.0).clamp(500.0, 900.0);
        let sidebar = Bounds::new(
            Point::new(origin.x + px(margin), origin.y + px(margin + 20.0)),
            size(px(SIDEBAR_WIDTH), px(height)),
        );
        let view_x = f32::from(origin.x) + margin + SIDEBAR_WIDTH + 12.0;
        let view_w = (f32::from(avail.width) - (view_x - f32::from(origin.x)) - margin).max(640.0);
        let geometry = (Some((view_x, f32::from(origin.y) + margin + 20.0)), Some((view_w, height)));

        let window = cx
            .open_window(
                WindowOptions {
                    window_bounds: Some(WindowBounds::Windowed(sidebar)),
                    window_min_size: Some(size(px(300.), px(400.))),
                    app_id: Some("l2-viewer".into()),
                    ..Default::default()
                },
                |window, cx| {
                    window.set_window_title("L2 Viewer");
                    cx.new(|cx| Controls::new(window, cx, geometry))
                },
            )
            .expect("open controls window");
        let _ = window;
        // Closing the controls window quits; the renderer exits when its stdin closes.
        cx.on_window_closed(|cx| cx.quit()).detach();
        cx.activate(true);
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats_numbers() {
        assert_eq!(thousands(1234567), "1,234,567");
        assert_eq!(format_range(0.05), "0.05");
        assert_eq!(format_range(30.0), "30");
        assert_eq!(format_range(2.5), "2.5");
    }

    #[test]
    fn field_filters() {
        assert!(Field::LidarIp.accepts('.'));
        assert!(!Field::LidarPort.accepts('.'));
        assert!(!Field::RangeMax.accepts('a'));
    }
}
