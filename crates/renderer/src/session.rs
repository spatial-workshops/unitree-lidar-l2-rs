//! App model: owns the connection to the lidar, the live preview, scans and files.
//!
//! Lives in the renderer process (next to the GPU, so point data never crosses the process
//! boundary). The UI process only sees [`EngineState`] snapshots.

use chrono::{DateTime, Local};
use glam::Vec3;
use l2_ipc::{
    ConnectionState, DeviceInfo, DisplaySource, EngineState, Event, HandheldInfo, RecordingInfo, ScanInfo, ScanMode,
};
use lidar_kit::filters::{self, FilterReport, FilterSettings};
use lidar_kit::odometry::{HandheldConfig, HandheldMapper, HandheldPhase, HandheldStatus, MapperResult};
use lidar_kit::recording::RawRecorder;
use lidar_kit::{
    demo, ply, CaptureBuffer, ConnectionConfig, LidarPacket, LidarPoint, LidarUdpConnection, PointCloud, Viewpoints,
    WorkMode,
};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime};

/// What the renderer should show next.
pub enum DisplayUpdate {
    /// A fixed cloud (scan, file, demo or handheld preview).
    Static { points: Arc<Vec<LidarPoint>>, fit: bool, recolor: bool },
    /// The capture buffer's live window (the renderer polls it).
    Live { fit: bool },
}

enum JobResult {
    Opened { path: PathBuf, result: Result<PointCloud, String> },
    Saved { what: &'static str, path: PathBuf, result: Result<(), String> },
}

/// Clean-up filters running on their own thread.
struct FilterJob {
    result: Receiver<Option<(Vec<LidarPoint>, FilterReport)>>,
    cancel: Arc<AtomicBool>,
}

struct Finishing {
    result: Receiver<MapperResult>,
    started_at: SystemTime,
}

pub struct Session {
    emit: Box<dyn Fn(Event)>,
    pub capture: Arc<CaptureBuffer>,
    connection: Option<LidarUdpConnection>,
    connection_state: ConnectionState,
    failure: Option<String>,
    device: DeviceInfo,
    show_no_data_hint: bool,
    connected_at: Instant,
    last_nudge: Instant,
    last_slow_update: Option<Instant>,
    last_rate_sample: Option<(Instant, usize, usize, usize)>,
    /// A work mode was written; the reset that applies it is due at this time.
    pending_reset: Option<Instant>,

    // Scanning.
    scanning: bool,
    scan_mode: ScanMode,
    scan_duration: f64,
    scan_started: Instant,
    scan_started_wall: SystemTime,
    scan_progress: f64,
    scan_point_count: usize,
    mapper: Option<Arc<HandheldMapper>>,
    finishing: Option<Finishing>,
    handheld_status: Option<HandheldStatus>,
    scan: Option<Arc<PointCloud>>,
    scan_points: Arc<Vec<LidarPoint>>,
    scan_name: String,
    scan_trajectory: Vec<Vec3>,

    // Clean-up filters (never change `scan_points`; the result is kept alongside).
    filter_settings: FilterSettings,
    filtered_points: Option<Arc<Vec<LidarPoint>>>,
    filter_report: Option<FilterReport>,
    filter_job: Option<FilterJob>,
    show_filtered: bool,

    // Display.
    source: DisplaySource,
    min_range: f32,
    max_range: f32,
    displayed_points: usize,
    display_update: Option<DisplayUpdate>,
    path_update: Option<Vec<Vec3>>,
    preview_revision: u64,
    has_fit_handheld: bool,
    last_color_range_at: Option<Instant>,

    jobs: Vec<(String, Receiver<JobResult>)>,
    last_sent: Option<EngineState>,
    /// Raw datagram recording (written on the receive thread).
    recorder: Arc<Mutex<Option<RawRecorder>>>,
    recording_name: String,
}

const MAX_RANGE_DEFAULT: f32 = 30.0;

impl Session {
    pub fn new(emit: impl Fn(Event) + 'static) -> Self {
        let capture = Arc::new(CaptureBuffer::default());
        capture.set_range_limits(0.05, MAX_RANGE_DEFAULT);
        let now = Instant::now();
        Self {
            emit: Box::new(emit),
            capture,
            connection: None,
            connection_state: ConnectionState::Disconnected,
            failure: None,
            device: DeviceInfo::default(),
            show_no_data_hint: false,
            connected_at: now,
            last_nudge: now,
            last_slow_update: None,
            last_rate_sample: None,
            pending_reset: None,
            scanning: false,
            scan_mode: ScanMode::Static,
            scan_duration: 10.0,
            scan_started: now,
            scan_started_wall: SystemTime::now(),
            scan_progress: 0.0,
            scan_point_count: 0,
            mapper: None,
            finishing: None,
            handheld_status: None,
            scan: None,
            scan_points: Arc::new(Vec::new()),
            scan_name: "Scan".into(),
            scan_trajectory: Vec::new(),
            filter_settings: FilterSettings::default(),
            filtered_points: None,
            filter_report: None,
            filter_job: None,
            show_filtered: false,
            source: DisplaySource::Live,
            min_range: 0.05,
            max_range: MAX_RANGE_DEFAULT,
            displayed_points: 0,
            display_update: None,
            path_update: None,
            preview_revision: 0,
            has_fit_handheld: false,
            last_color_range_at: None,
            jobs: Vec::new(),
            last_sent: None,
            recorder: Arc::new(Mutex::new(None)),
            recording_name: String::new(),
        }
    }

    pub fn is_connected(&self) -> bool {
        matches!(self.connection_state, ConnectionState::WaitingForData | ConnectionState::Streaming)
    }

    /// Whether `tick` needs to run (otherwise the event loop can sleep).
    pub fn is_active(&self) -> bool {
        self.connection.is_some() || self.finishing.is_some() || !self.jobs.is_empty() || self.filter_job.is_some()
    }

    pub fn take_display_update(&mut self) -> Option<DisplayUpdate> {
        self.display_update.take()
    }

    pub fn take_path_update(&mut self) -> Option<Vec<Vec3>> {
        self.path_update.take()
    }

    pub fn set_levelling(&self, on: bool) {
        self.capture.set_levelling(on);
    }

    pub fn set_displayed_points(&mut self, n: usize) {
        self.displayed_points = n;
    }

    pub fn title(&self) -> String {
        match self.source {
            DisplaySource::Live => "Live".into(),
            DisplaySource::Scan if self.showing_filtered() => format!("{} (filtered)", self.scan_name),
            DisplaySource::Scan => self.scan_name.clone(),
        }
    }

    fn error(&self, title: &str, message: impl Into<String>) {
        (self.emit)(Event::Error { title: title.into(), message: message.into() });
    }

    fn notice(&self, message: impl Into<String>) {
        (self.emit)(Event::Notice { message: message.into() });
    }

    // --- Connection ---

    pub fn connect(&mut self, lidar_ip: &str, lidar_port: u16, local_port: u16) {
        self.disconnect();
        self.failure = None;
        let config =
            ConnectionConfig { lidar_ip: lidar_ip.trim().to_string(), lidar_port, local_port, ..Default::default() };
        let conn = LidarUdpConnection::new(config);
        let (c1, c2) = (self.capture.clone(), self.capture.clone());
        let recorder = self.recorder.clone();
        let started = conn.start(
            Arc::new(move |packet: LidarPacket| c1.ingest(&packet)),
            Some(Arc::new(move |bytes: &[u8]| {
                c2.note_datagram(bytes.len());
                if let Some(r) = recorder.lock().unwrap().as_mut() {
                    let _ = r.write(bytes);
                }
            })),
        );
        if let Err(e) = started {
            self.connection_state = ConnectionState::Failed;
            self.failure = Some(e.to_string());
            self.error("Could not connect", e.to_string());
            return;
        }
        // The L2 starts spinning on power-up by default, but ask anyway in case it was left
        // in standby, and ask for its firmware version.
        conn.start_rotation();
        conn.request_version();
        self.connection = Some(conn);
        self.capture.reset();
        self.last_rate_sample = None;
        self.connected_at = Instant::now();
        self.last_nudge = self.connected_at;
        self.last_slow_update = None;
        self.connection_state = ConnectionState::WaitingForData;
        self.show_no_data_hint = false;
        self.device = DeviceInfo::default();
        self.set_source(DisplaySource::Live); // (re)attaches the renderer to the live window
    }

    pub fn disconnect(&mut self) {
        if self.scanning {
            self.finish_scan();
        }
        self.stop_recording();
        if let Some(conn) = self.connection.take() {
            conn.stop();
        }
        if self.connection_state != ConnectionState::Failed {
            self.connection_state = ConnectionState::Disconnected;
        }
        self.device.packets_per_second = 0;
        self.device.points_per_second = 0;
        self.device.imu_per_second = 0;
        self.device.imu_missing = false;
        self.pending_reset = None;
        self.show_no_data_hint = false;
    }

    pub fn start_motor(&self) {
        if let Some(c) = &self.connection {
            c.start_rotation();
        }
    }

    pub fn stop_motor(&self) {
        if let Some(c) = &self.connection {
            c.stop_rotation();
        }
    }

    /// Writes the work mode now and resets the lidar a second later (see `tick`), as
    /// Unitree's SDK examples do.
    pub fn set_work_mode(&mut self, mode: u32) {
        let mode = WorkMode(mode & !WorkMode::SERIAL);
        let Some(c) = &self.connection else { return };
        if self.scanning {
            self.notice("Finish the scan before changing lidar settings");
            return;
        }
        c.send(&lidar_kit::protocol::work_mode_packet(mode));
        self.pending_reset = Some(Instant::now() + Duration::from_secs(1));
        log::info!("work mode {} ({}) written; resetting the lidar", mode.0, mode.describe());
        self.notice(format!("Lidar settings saved ({}); the lidar is restarting…", mode.describe()));
    }

    // --- Scanning ---

    pub fn start_scan(&mut self, mode: ScanMode, duration: f64, use_imu: bool, lidar_inertial: bool) {
        if !self.is_connected() || self.scanning || self.finishing.is_some() {
            return;
        }
        self.scan_mode = mode;
        self.scan_duration = duration.max(1.0);
        self.scan_progress = 0.0;
        self.scan_point_count = 0;
        self.scan_started = Instant::now();
        self.scan_started_wall = SystemTime::now();
        match mode {
            ScanMode::Static => {
                self.capture.begin_scan();
                self.handheld_status = None;
                self.scanning = true;
            }
            ScanMode::Handheld => {
                let config =
                    HandheldConfig { max_range: self.max_range, use_imu, lidar_inertial, ..Default::default() };
                let mapper = Arc::new(HandheldMapper::new(config));
                let tap = mapper.clone();
                self.capture.set_tap(Some(Arc::new(move |p: &LidarPacket| tap.ingest(p))));
                self.mapper = Some(mapper);
                self.scanning = true;
                self.handheld_status = Some(HandheldStatus::default());
                self.has_fit_handheld = false;
                self.preview_revision = 0;
                self.last_color_range_at = None;
                self.scan = None;
                self.scan_points = Arc::new(Vec::new());
                self.clear_filtered();
                self.scan_trajectory.clear();
                self.scan_name = "Handheld (recording)".into();
                self.set_source(DisplaySource::Scan);
            }
        }
    }

    pub fn finish_scan(&mut self) {
        if !self.scanning {
            return;
        }
        self.scanning = false;
        if let Some(mapper) = self.mapper.take() {
            self.capture.set_tap(None);
            let result = mapper.finish();
            self.finishing = Some(Finishing { result, started_at: self.scan_started_wall });
            return;
        }
        let points = self.capture.end_scan();
        self.scan_progress = 1.0;
        let cloud = PointCloud {
            points,
            captured_at: self.scan_started_wall,
            duration: self.scan_started.elapsed().as_secs_f64(),
            // The lidar sat at the origin (levelling rotates about it).
            viewpoints: Viewpoints::Fixed(Vec3::ZERO),
        };
        self.scan_trajectory.clear();
        self.scan_name = format!("Scan {}", time_of_day(self.scan_started_wall));
        self.set_scan(cloud);
        self.set_source(DisplaySource::Scan); // refreshes the display and frames the cloud
    }

    fn set_scan(&mut self, cloud: PointCloud) {
        // The renderer and the scan share the points; the cloud keeps its metadata.
        let points = Arc::new(cloud.points);
        self.scan_points = points.clone();
        self.scan = Some(Arc::new(PointCloud { points: Vec::new(), ..cloud }));
        // A new scan is shown as captured first; its filtered version is prepared meanwhile.
        self.show_filtered = false;
        self.clear_filtered();
        self.run_filters();
    }

    fn clear_filtered(&mut self) {
        if let Some(job) = self.filter_job.take() {
            job.cancel.store(true, Ordering::Relaxed);
        }
        self.filtered_points = None;
        self.filter_report = None;
    }

    // --- Clean-up filters ---

    pub fn set_filters(&mut self, settings: FilterSettings) {
        if settings == self.filter_settings {
            return;
        }
        self.filter_settings = settings;
        self.run_filters();
    }

    /// Shows the filtered (true) or the original scan. Shown as soon as it's ready.
    pub fn show_filtered(&mut self, on: bool) {
        let was = self.showing_filtered();
        self.show_filtered = on;
        if self.showing_filtered() != was {
            self.refresh_display(false);
        }
    }

    pub fn toggle_filtered(&mut self) {
        if self.source == DisplaySource::Scan && self.filter_settings.any() && self.scan.is_some() {
            self.show_filtered(!self.show_filtered);
        }
    }

    fn showing_filtered(&self) -> bool {
        self.show_filtered && self.filtered_points.is_some() && self.mapper.is_none()
    }

    /// (Re)starts the filters on the current scan, cancelling a run in progress. A filtered
    /// version already on screen stays there until the new one is ready.
    fn run_filters(&mut self) {
        if let Some(job) = self.filter_job.take() {
            job.cancel.store(true, Ordering::Relaxed);
        }
        let Some(scan) = self.scan.clone().filter(|_| self.filter_settings.any() && !self.scan_points.is_empty())
        else {
            let was_showing = self.showing_filtered();
            self.clear_filtered();
            self.show_filtered = false;
            if was_showing {
                self.refresh_display(false);
            }
            return;
        };
        let (tx, rx) = mpsc::channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let (points, settings, flag) = (self.scan_points.clone(), self.filter_settings, cancel.clone());
        std::thread::Builder::new()
            .name("L2 filters".into())
            .spawn(move || {
                let _ = tx.send(filters::apply(&points, &scan.viewpoints, &settings, &flag));
            })
            .expect("spawn filter thread");
        self.filter_job = Some(FilterJob { result: rx, cancel });
    }

    fn poll_filters(&mut self) {
        let Some(job) = &self.filter_job else { return };
        match job.result.try_recv() {
            Ok(Some((points, report))) => {
                self.filter_job = None;
                log::info!("filters: {report:?}");
                self.filtered_points = Some(Arc::new(points));
                self.filter_report = Some(report);
                if self.showing_filtered() {
                    self.refresh_display(false);
                }
            }
            Ok(None) => self.filter_job = None,
            Err(TryRecvError::Empty) => {}
            Err(TryRecvError::Disconnected) => {
                self.filter_job = None;
                self.error("Filtering failed", "The filter thread stopped unexpectedly.");
            }
        }
    }

    /// Handheld: show the mapper's latest preview (built on its own thread; never blocks).
    fn update_handheld_preview(&mut self, now: Instant, slow: bool) {
        let Some(mapper) = self.mapper.clone() else { return };
        if slow {
            let snap = mapper.snapshot();
            self.scan_point_count = snap.status.output_points;
            self.handheld_status = Some(snap.status);
            if self.source == DisplaySource::Scan {
                self.path_update = Some(snap.trajectory);
            }
        }
        if self.source != DisplaySource::Scan {
            return;
        }
        let Some((points, revision)) = mapper.preview(self.preview_revision) else { return };
        self.preview_revision = revision;
        let fit = !self.has_fit_handheld && points.len() > 20_000;
        if fit {
            self.has_fit_handheld = true;
        }
        let recolor = fit || self.last_color_range_at.is_none_or(|t| now - t > Duration::from_secs(2));
        if recolor {
            self.last_color_range_at = Some(now);
        }
        self.displayed_points = points.len();
        self.display_update = Some(DisplayUpdate::Static { points, fit, recolor });
    }

    fn poll_finishing(&mut self) {
        let Some(f) = &self.finishing else { return };
        match f.result.try_recv() {
            Ok(result) => {
                let started = f.started_at;
                self.finishing = None;
                self.handheld_status = Some(result.status);
                self.scan_trajectory = result.trajectory;
                self.scan_name = format!("Handheld {}", time_of_day(started));
                self.set_scan(result.cloud);
                self.set_source(DisplaySource::Scan);
            }
            Err(TryRecvError::Empty) => {}
            Err(TryRecvError::Disconnected) => {
                self.finishing = None;
                self.error("Handheld scan failed", "The mapper stopped unexpectedly.");
            }
        }
    }

    // --- Files ---

    pub fn load_demo(&mut self) {
        self.disconnect();
        self.connection_state = ConnectionState::Disconnected;
        self.scan_trajectory.clear();
        self.handheld_status = None;
        self.set_scan(demo::make_room(400_000, 42));
        self.scan_name = "Demo room (synthetic)".into();
        self.set_source(DisplaySource::Scan);
    }

    pub fn open_ply(&mut self, path: PathBuf) {
        let (tx, rx) = mpsc::channel();
        let p = path.clone();
        std::thread::spawn(move || {
            let result = ply::read(&p).map_err(|e| e.to_string());
            let _ = tx.send(JobResult::Opened { path: p, result });
        });
        self.jobs.push((format!("Opening {}…", file_name(&path)), rx));
    }

    pub fn export_ply(&mut self, path: PathBuf) {
        let Some(scan) = &self.scan else {
            self.error("Nothing to export", "Capture a scan or open a file first.");
            return;
        };
        let (captured_at, duration) = (scan.captured_at, scan.duration);
        // Saves what is shown: the filtered version when it's on screen.
        let points = self.displayed_scan_points();
        let (tx, rx) = mpsc::channel();
        let p = path.clone();
        std::thread::spawn(move || {
            let result = ply::write_points(&points, captured_at, duration, &p).map_err(|e| e.to_string());
            let _ = tx.send(JobResult::Saved { what: "scan", path: p, result });
        });
        self.jobs.push((format!("Saving {}…", file_name(&path)), rx));
    }

    pub fn export_trajectory(&mut self, path: PathBuf) {
        if self.scan_trajectory.is_empty() {
            return;
        }
        let mut csv = String::from("frame,x,y,z\n");
        for (i, p) in self.scan_trajectory.iter().enumerate() {
            csv += &format!("{i},{},{},{}\n", p.x, p.y, p.z);
        }
        match ply::write_atomically(&path, csv.as_bytes()) {
            Ok(()) => self.notice(format!("Saved {}", file_name(&path))),
            Err(e) => self.error("Could not save the trajectory", e.to_string()),
        }
    }

    // --- Raw recording ---

    pub fn start_recording(&mut self, path: PathBuf) {
        self.stop_recording();
        match RawRecorder::create(&path) {
            Ok(r) => {
                *self.recorder.lock().unwrap() = Some(r);
                self.recording_name = file_name(&path);
            }
            Err(e) => self.error("Could not start recording", format!("{}: {e}", path.display())),
        }
    }

    pub fn stop_recording(&mut self) {
        let Some(r) = self.recorder.lock().unwrap().take() else { return };
        let (seconds, megabytes) = (r.elapsed(), r.bytes() as f64 / 1e6);
        match r.finish() {
            Ok(()) => self.notice(format!("Saved {} ({:.0} s, {:.0} MB)", self.recording_name, seconds, megabytes)),
            Err(e) => self.error("Could not save recording", e.to_string()),
        }
    }

    fn recording_info(&self) -> Option<RecordingInfo> {
        self.recorder.lock().unwrap().as_ref().map(|r| RecordingInfo {
            file_name: self.recording_name.clone(),
            seconds: r.elapsed() as u32,
            megabytes: (r.bytes() as f64 / 1e6 * 10.0).round() as f32 / 10.0,
        })
    }

    fn poll_jobs(&mut self) {
        let mut i = 0;
        while i < self.jobs.len() {
            match self.jobs[i].1.try_recv() {
                Ok(result) => {
                    self.jobs.remove(i);
                    self.handle_job(result);
                }
                Err(TryRecvError::Disconnected) => {
                    self.jobs.remove(i);
                }
                Err(TryRecvError::Empty) => i += 1,
            }
        }
    }

    fn handle_job(&mut self, result: JobResult) {
        match result {
            JobResult::Opened { path, result: Ok(cloud) } => {
                self.scan_trajectory.clear();
                self.handheld_status = None;
                self.set_scan(cloud);
                self.scan_name = file_name(&path);
                self.set_source(DisplaySource::Scan);
            }
            JobResult::Opened { path, result: Err(e) } => {
                self.error(&format!("Could not open {}", file_name(&path)), e);
            }
            JobResult::Saved { path, result: Ok(()), .. } => self.notice(format!("Saved {}", file_name(&path))),
            JobResult::Saved { what, result: Err(e), .. } => self.error(&format!("Could not save the {what}"), e),
        }
    }

    // --- Display ---

    pub fn set_range_filter(&mut self, min: f32, max: f32) {
        if min.is_finite() && max.is_finite() && min >= 0.0 && max > min {
            self.min_range = min;
            self.max_range = max;
            self.capture.set_range_limits(min, max);
        }
    }

    /// Switches between the live window and the scan, and frames the result.
    pub fn set_source(&mut self, source: DisplaySource) {
        self.source = source;
        self.refresh_display(true);
    }

    fn refresh_display(&mut self, fit: bool) {
        match self.source {
            DisplaySource::Scan => {
                if self.mapper.is_some() {
                    // Handheld recording: the tick fills the view from the mapper's preview.
                    self.preview_revision = 0;
                    self.has_fit_handheld = !fit;
                    self.display_update =
                        Some(DisplayUpdate::Static { points: Arc::new(Vec::new()), fit: false, recolor: false });
                    return;
                }
                let points = self.displayed_scan_points();
                self.displayed_points = points.len();
                // Switching between original and filtered keeps the colours, for comparison.
                self.display_update = Some(DisplayUpdate::Static { points, fit, recolor: fit });
                self.path_update = Some(self.scan_trajectory.clone());
            }
            DisplaySource::Live => {
                self.path_update = Some(Vec::new());
                self.displayed_points = self.capture.live_count();
                self.display_update = Some(DisplayUpdate::Live { fit });
            }
        }
    }

    fn displayed_scan_points(&self) -> Arc<Vec<LidarPoint>> {
        match &self.filtered_points {
            Some(f) if self.showing_filtered() => f.clone(),
            _ => self.scan_points.clone(),
        }
    }

    // --- Timer ---

    /// Runs at ~10 Hz while active. Point data never passes through here in live mode.
    pub fn tick(&mut self) {
        self.poll_jobs();
        self.poll_finishing();
        self.poll_filters();
        if self.connection.is_none() {
            return;
        }
        let now = Instant::now();
        if self.pending_reset.is_some_and(|t| now >= t) {
            self.pending_reset = None;
            if let Some(c) = &self.connection {
                c.send(&lidar_kit::protocol::reset_packet());
            }
            // Treat the restart like a fresh connection.
            self.connected_at = now;
            self.last_nudge = now;
            self.last_rate_sample = None;
            self.device.imu_missing = false;
        }
        let slow = self.last_slow_update.is_none_or(|t| now - t >= Duration::from_millis(500));
        if slow {
            self.last_slow_update = Some(now);
        }

        let last_packet_at = self.capture.snapshot_stats().last_packet_at;
        if last_packet_at.is_some_and(|t| now - t < Duration::from_secs(2)) {
            self.connection_state = ConnectionState::Streaming;
            self.show_no_data_hint = false;
        } else if self.connection_state == ConnectionState::Streaming {
            self.connection_state = ConnectionState::WaitingForData;
            self.show_no_data_hint = true;
        } else if self.connection_state == ConnectionState::WaitingForData {
            self.show_no_data_hint = now - self.connected_at > Duration::from_secs(3);
            if now - self.last_nudge > Duration::from_secs(2) {
                // Keep nudging the lidar while we wait (e.g. it is still booting).
                self.last_nudge = now;
                if let Some(c) = &self.connection {
                    c.start_rotation();
                    c.request_version();
                }
            }
        }

        if slow {
            self.update_device_info(now);
        }
        if self.scanning && self.mapper.is_some() {
            self.update_handheld_preview(now, slow);
        }
        if self.scanning {
            let elapsed = self.scan_started.elapsed().as_secs_f64();
            self.scan_progress = ((elapsed / self.scan_duration).min(1.0) * 100.0).round() / 100.0;
            if slow && self.mapper.is_none() {
                self.scan_point_count = self.capture.scan_point_count();
            }
            if elapsed >= self.scan_duration {
                self.finish_scan();
            }
        }
    }

    fn update_device_info(&mut self, now: Instant) {
        let s = self.capture.snapshot_stats();
        let packets = s.point_packets + s.imu_packets + s.other_packets;
        match self.last_rate_sample {
            Some((t, p, n, i)) => {
                let dt = (now - t).as_secs_f64();
                if dt >= 1.0 {
                    self.device.packets_per_second = ((packets - p) as f64 / dt).round() as u32;
                    self.device.points_per_second = ((s.points_received - n) as f64 / dt).round() as u32;
                    self.device.imu_per_second = ((s.imu_packets - i) as f64 / dt).round() as u32;
                    self.last_rate_sample = Some((now, packets, s.points_received, s.imu_packets));
                    self.device.imu_missing = self.connection_state == ConnectionState::Streaming
                        && now - self.connected_at > Duration::from_secs(3)
                        && self.device.points_per_second > 0
                        && self.device.imu_per_second == 0;
                }
            }
            None => self.last_rate_sample = Some((now, packets, s.points_received, s.imu_packets)),
        }
        let round = |v: f32, step: f32| (v / step).round() * step;
        self.device.firmware = s.version.map(|v| format!("{} (hw {})", v.software_string(), v.hardware_string()));
        self.device.apd_temperature = s.state.map(|st| round(st.apd_temperature, 0.1));
        self.device.imu_temperature = s.state.map(|st| round(st.imu_temperature, 0.1));
        self.device.dirty_index = s.state.map(|st| round(st.dirty_index, 0.001));
        self.device.acceleration = s.imu.map(|imu| imu.linear_acceleration.map(|v| round(v, 0.05)));
        if self.source == DisplaySource::Live {
            self.displayed_points = self.capture.live_count();
        }
    }

    // --- State for the UI ---

    fn status_text(&self) -> String {
        match self.connection_state {
            ConnectionState::Disconnected => "Not connected".into(),
            ConnectionState::WaitingForData if self.show_no_data_hint => {
                "No data yet — see the connection checklist".into()
            }
            ConnectionState::WaitingForData => "Listening for the lidar…".into(),
            ConnectionState::Streaming => "Streaming".into(),
            ConnectionState::Failed => self.failure.clone().unwrap_or_else(|| "Connection failed".into()),
        }
    }

    pub fn engine_state(&self) -> EngineState {
        let handheld = self.handheld_status.as_ref().map(|s| HandheldInfo {
            initializing: s.phase == HandheldPhase::Initializing,
            distance_travelled: s.distance_travelled,
            frames_processed: s.frames_processed,
            frames_degraded: s.frames_degraded,
            last_correspondences: s.last_correspondences,
            last_iterations: s.last_iterations,
            last_rmse: s.last_rmse,
            imu_in_sync: s.imu_in_sync,
            started_moving: s.started_moving,
            tilted: s.tilted,
            lost: s.lost,
        });
        let scan = self.scan.as_ref().map(|scan| {
            let has_trajectory = !self.scan_trajectory.is_empty();
            let captured: DateTime<Local> = scan.captured_at.into();
            ScanInfo {
                name: self.scan_name.clone(),
                point_count: self.scan_points.len(),
                has_trajectory,
                path_length: self.handheld_status.as_ref().filter(|_| has_trajectory).map(|s| s.distance_travelled),
                frames_processed: self.handheld_status.as_ref().map_or(0, |s| s.frames_processed),
                frames_degraded: self.handheld_status.as_ref().map_or(0, |s| s.frames_degraded),
                file_stem: format!("L2-{}", captured.format("%Y%m%d-%H%M%S")),
                filtering: self.filter_job.is_some(),
                // What was asked for: while the filters run, the original stays on screen.
                showing_filtered: self.show_filtered && self.filter_settings.any(),
                filtered_point_count: self.filtered_points.as_ref().map(|f| f.len()),
                filter_report: self.filter_report.clone(),
                has_viewpoints: scan.viewpoints.is_known(),
            }
        });
        EngineState {
            connection: self.connection_state,
            status_text: self.status_text(),
            show_no_data_hint: self.show_no_data_hint,
            device: self.device.clone(),
            scanning: self.scanning,
            finishing: self.finishing.is_some(),
            scan_mode: self.scan_mode,
            scan_progress: self.scan_progress,
            scan_point_count: self.scan_point_count,
            handheld,
            scan,
            source: self.source,
            title: self.title(),
            displayed_points: self.displayed_points,
            busy: self.jobs.first().map(|(label, _)| label.clone()),
            recording: self.recording_info(),
        }
    }

    /// Sends the state to the UI if it changed since the last call.
    pub fn publish(&mut self) {
        let state = self.engine_state();
        if self.last_sent.as_ref() != Some(&state) {
            (self.emit)(Event::State(Box::new(state.clone())));
            self.last_sent = Some(state);
        }
    }
}

fn time_of_day(t: SystemTime) -> String {
    let local: DateTime<Local> = t.into();
    local.format("%H:%M:%S").to_string()
}

fn file_name(path: &Path) -> String {
    path.file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| path.display().to_string())
}
