//! Settings remembered between launches (connection, display and scan preferences).

use l2_ipc::{DisplaySettings, ScanMode, DEFAULT_HOST_PORT, DEFAULT_LIDAR_IP, DEFAULT_LIDAR_PORT};
use lidar_kit::FilterSettings;
use serde::{Deserialize, Serialize};
use std::path::PathBuf;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Prefs {
    pub lidar_ip: String,
    pub lidar_port: u16,
    pub local_port: u16,
    pub display: DisplaySettings,
    pub range_min: f32,
    pub range_max: f32,
    pub scan_mode: ScanMode,
    pub static_duration: f64,
    pub handheld_duration: f64,
    pub handheld_uses_imu: bool,
    /// Track handheld scans with the lidar-inertial filter (experimental) instead of
    /// gyro-aided scan matching.
    pub lidar_inertial: bool,
    /// Work-mode options for Device › Lidar settings.
    pub lidar_wide_fov: bool,
    pub lidar_imu: bool,
    pub lidar_spin_on_power_up: bool,
    /// Clean-up filters for scans.
    pub filters: FilterSettings,
    pub last_directory: Option<PathBuf>,
}

impl Default for Prefs {
    fn default() -> Self {
        Self {
            lidar_ip: DEFAULT_LIDAR_IP.into(),
            lidar_port: DEFAULT_LIDAR_PORT,
            local_port: DEFAULT_HOST_PORT,
            display: DisplaySettings::default(),
            range_min: 0.05,
            range_max: 30.0,
            scan_mode: ScanMode::Static,
            static_duration: 10.0,
            handheld_duration: 60.0,
            handheld_uses_imu: true,
            lidar_inertial: false,
            lidar_wide_fov: false,
            lidar_imu: true,
            lidar_spin_on_power_up: true,
            filters: FilterSettings::default(),
            last_directory: None,
        }
    }
}

fn path() -> Option<PathBuf> {
    Some(dirs::config_dir()?.join("l2-viewer").join("settings.json"))
}

impl Prefs {
    pub fn load() -> Prefs {
        path()
            .and_then(|p| std::fs::read(p).ok())
            .and_then(|data| serde_json::from_slice(&data).ok())
            .unwrap_or_default()
    }

    pub fn save(&self) {
        let Some(p) = path() else { return };
        if let Some(dir) = p.parent() {
            let _ = std::fs::create_dir_all(dir);
        }
        if let Ok(json) = serde_json::to_vec_pretty(self) {
            if let Err(e) = std::fs::write(&p, json) {
                log::warn!("could not save settings to {}: {e}", p.display());
            }
        }
    }

    pub fn scan_duration(&self) -> f64 {
        match self.scan_mode {
            ScanMode::Static => self.static_duration,
            ScanMode::Handheld => self.handheld_duration,
        }
    }
}
