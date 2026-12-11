//! Messages exchanged between the two processes of L2 Viewer.
//!
//! The UI process ("chrome", GPUI) spawns the renderer process (winit + wgpu) and writes one
//! JSON [`Command`] per line to its stdin. The renderer owns the lidar connection, scans and
//! the GPU, and writes one JSON [`Event`] per line to its stdout. Logs go to stderr.
//!
//! ```text
//! chrome ──stdin──▶ {"cmd":"connect","lidar_ip":"192.168.1.62","lidar_port":6101,"local_port":6201}
//! chrome ◀─stdout── {"event":"state", "connection":"streaming", ...}
//! ```
//!
//! For hand testing, the renderer also accepts a bare command name for commands without
//! fields (`load_demo`, `reset_view`, `disconnect`, …).

use lidar_kit::{ColorField, FilterReport, FilterSettings};
use serde::{Deserialize, Serialize};
use std::path::PathBuf;

pub use lidar_kit::protocol::{DEFAULT_HOST_PORT, DEFAULT_LIDAR_IP, DEFAULT_LIDAR_PORT};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ScanMode {
    /// The lidar stays still for a timed scan.
    #[default]
    Static,
    /// Walk around holding the lidar; motion is corrected with the gyro and ICP.
    Handheld,
}

impl ScanMode {
    pub fn title(self) -> &'static str {
        match self {
            ScanMode::Static => "Static",
            ScanMode::Handheld => "Handheld",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DisplaySource {
    #[default]
    Live,
    Scan,
}

impl DisplaySource {
    pub fn title(self) -> &'static str {
        match self {
            DisplaySource::Live => "Live",
            DisplaySource::Scan => "Scan",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DisplaySettings {
    pub color_field: ColorField,
    /// Point diameter in logical pixels.
    pub point_size: f32,
    pub show_grid: bool,
    pub show_axes: bool,
    pub show_trajectory: bool,
    /// Rotate live points and static scans so gravity (from the IMU) points along −Z.
    #[serde(default = "default_true")]
    pub level_with_gravity: bool,
    /// While the camera moves, draw at most `interactive_point_budget` points of a big cloud
    /// (the full cloud is drawn again once it stops). Off: always draw everything.
    #[serde(default = "default_true")]
    pub limit_points_while_moving: bool,
    #[serde(default = "default_point_budget")]
    pub interactive_point_budget: u32,
}

/// Default number of points drawn while the camera moves.
pub const DEFAULT_POINT_BUDGET: u32 = 2_000_000;
/// Range offered for the interactive point budget.
pub const POINT_BUDGET_RANGE: (u32, u32) = (1_000_000, 10_000_000);

fn default_point_budget() -> u32 {
    DEFAULT_POINT_BUDGET
}

fn default_true() -> bool {
    true
}

impl Default for DisplaySettings {
    fn default() -> Self {
        Self {
            color_field: ColorField::Height,
            point_size: 2.0,
            show_grid: true,
            show_axes: true,
            show_trajectory: true,
            level_with_gravity: true,
            limit_points_while_moving: true,
            interactive_point_budget: DEFAULT_POINT_BUDGET,
        }
    }
}

/// Chrome → renderer.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "cmd", rename_all = "snake_case")]
pub enum Command {
    Connect {
        lidar_ip: String,
        lidar_port: u16,
        local_port: u16,
    },
    Disconnect,
    StartMotor,
    StopMotor,
    /// Write the lidar's work mode (see `lidar_kit::WorkMode`) and reset it so it applies.
    SetWorkMode {
        mode: u32,
    },
    /// `duration` in seconds (for handheld scans, the maximum duration).
    StartScan {
        mode: ScanMode,
        duration: f64,
        use_imu: bool,
        /// Track with the lidar-inertial filter instead of gyro-aided scan matching.
        #[serde(default)]
        lidar_inertial: bool,
    },
    /// Stop a static scan early / finish a handheld scan.
    FinishScan,
    SetSource {
        source: DisplaySource,
    },
    Display {
        settings: DisplaySettings,
    },
    /// Returns closer than `min` or farther than `max` metres are discarded.
    RangeFilter {
        min: f32,
        max: f32,
    },
    /// Clean-up filters for scans (they never change the scan; see `show_filtered`).
    SetFilters {
        settings: FilterSettings,
    },
    /// Show the filtered version of the scan (true) or the original.
    ShowFiltered {
        on: bool,
    },
    ResetView,
    LoadDemo,
    OpenPly {
        path: PathBuf,
    },
    ExportPly {
        path: PathBuf,
    },
    ExportTrajectory {
        path: PathBuf,
    },
    /// Record every raw datagram from the lidar to an `.l2raw` file until `stop_recording`.
    StartRecording {
        path: PathBuf,
    },
    StopRecording,
    /// Bring the 3D window to the front.
    Raise,
    Quit,
}

impl Command {
    /// Parses one line: JSON, or a bare command name for commands without fields.
    pub fn parse(line: &str) -> Result<Command, String> {
        let line = line.trim();
        if line.starts_with('{') {
            serde_json::from_str(line).map_err(|e| e.to_string())
        } else {
            serde_json::from_value(serde_json::json!({ "cmd": line })).map_err(|e| e.to_string())
        }
    }

    pub fn to_line(&self) -> String {
        serde_json::to_string(self).expect("commands serialise")
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ConnectionState {
    #[default]
    Disconnected,
    WaitingForData,
    Streaming,
    Failed,
}

/// What the Device section shows.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct DeviceInfo {
    pub firmware: Option<String>,
    pub packets_per_second: u32,
    pub points_per_second: u32,
    pub apd_temperature: Option<f32>,
    pub imu_temperature: Option<f32>,
    pub dirty_index: Option<f32>,
    /// m/s²
    pub acceleration: Option<[f32; 3]>,
    #[serde(default)]
    pub imu_per_second: u32,
    /// Points are streaming but no IMU data: the lidar's work mode has the IMU off.
    #[serde(default)]
    pub imu_missing: bool,
}

/// Live status of a handheld scan.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct HandheldInfo {
    pub initializing: bool,
    pub distance_travelled: f32,
    pub frames_processed: usize,
    pub frames_degraded: usize,
    pub last_correspondences: usize,
    pub last_iterations: usize,
    pub last_rmse: f32,
    pub imu_in_sync: bool,
    /// The scanner was moving when tracking started.
    #[serde(default)]
    pub started_moving: bool,
    /// The lidar was held more than 45° from upright at the start.
    #[serde(default)]
    pub tilted: bool,
    /// Tracking is lost right now; no points are added until it locks on again.
    #[serde(default)]
    pub lost: bool,
}

/// The last finished scan (or loaded file).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct ScanInfo {
    pub name: String,
    pub point_count: usize,
    /// Handheld scans have a sensor path.
    pub has_trajectory: bool,
    pub path_length: Option<f32>,
    pub frames_processed: usize,
    pub frames_degraded: usize,
    /// Suggested file name stem, e.g. `L2-20250101-120000`.
    pub file_stem: String,
    /// The clean-up filters are running.
    #[serde(default)]
    pub filtering: bool,
    /// The view (and Export) shows the filtered version.
    #[serde(default)]
    pub showing_filtered: bool,
    #[serde(default)]
    pub filtered_point_count: Option<usize>,
    #[serde(default)]
    pub filter_report: Option<FilterReport>,
    /// The scan records where the lidar was (needed by "prefer close measurements").
    #[serde(default)]
    pub has_viewpoints: bool,
}

/// An `.l2raw` recording in progress.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct RecordingInfo {
    pub file_name: String,
    pub seconds: u32,
    pub megabytes: f32,
}

/// Everything the sidebar shows, sent whenever it changes (at most ~10 times a second).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct EngineState {
    pub connection: ConnectionState,
    pub status_text: String,
    /// Waiting for data for more than a few seconds: show the connection checklist.
    pub show_no_data_hint: bool,
    pub device: DeviceInfo,
    pub scanning: bool,
    /// Handheld: remaining frames are being processed after the scan stopped.
    pub finishing: bool,
    /// Mode of the scan in progress.
    pub scan_mode: ScanMode,
    /// 0…1
    pub scan_progress: f64,
    pub scan_point_count: usize,
    pub handheld: Option<HandheldInfo>,
    pub scan: Option<ScanInfo>,
    pub source: DisplaySource,
    /// "Live", or the scan's name.
    pub title: String,
    pub displayed_points: usize,
    /// A file is being read or written.
    pub busy: Option<String>,
    pub recording: Option<RecordingInfo>,
}

/// Renderer → chrome.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "event", rename_all = "snake_case")]
pub enum Event {
    /// The window and GPU are up.
    Ready {
        adapter: String,
        backend: String,
    },
    State(Box<EngineState>),
    /// Something worth a line in the status bar (e.g. "Saved scan.ply").
    Notice {
        message: String,
    },
    /// Something failed; chrome shows an alert.
    Error {
        title: String,
        message: String,
    },
}

impl Event {
    pub fn parse(line: &str) -> Result<Event, String> {
        serde_json::from_str(line).map_err(|e| e.to_string())
    }

    pub fn to_line(&self) -> String {
        serde_json::to_string(self).expect("events serialise")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn commands_round_trip() {
        let cmds = [
            Command::Connect { lidar_ip: "192.168.1.62".into(), lidar_port: 6101, local_port: 6201 },
            Command::StartScan { mode: ScanMode::Handheld, duration: 60.0, use_imu: true, lidar_inertial: false },
            Command::Display { settings: DisplaySettings::default() },
            Command::OpenPly { path: "/tmp/a b.ply".into() },
            Command::LoadDemo,
            Command::SetFilters { settings: FilterSettings::default() },
            Command::ShowFiltered { on: true },
        ];
        for c in cmds {
            assert_eq!(Command::parse(&c.to_line()).unwrap(), c);
        }
        assert_eq!(Command::parse("load_demo").unwrap(), Command::LoadDemo);
        assert_eq!(Command::parse("  reset_view \n").unwrap(), Command::ResetView);
        assert!(Command::parse("connect").is_err());
    }

    #[test]
    fn events_round_trip() {
        let e = Event::State(Box::new(EngineState { title: "Live".into(), ..Default::default() }));
        assert_eq!(Event::parse(&e.to_line()).unwrap(), e);
        let e = Event::Error { title: "t".into(), message: "m".into() };
        assert_eq!(Event::parse(&e.to_line()).unwrap(), e);
    }
}
