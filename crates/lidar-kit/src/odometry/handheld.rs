//! Odometry for handheld scanning.
//!
//! With the IMU (the default) this runs [`LioOdometry`]: a tightly coupled lidar-inertial
//! iterated Kalman filter with point-to-plane matching (FAST-LIO2 / Point-LIO style). With
//! the IMU turned off it falls back to lidar-only ICP ([`IcpOdometry`]).
//!
//! Not thread-safe: feed and process it from one thread (see [`super::HandheldMapper`]).

use super::icp_odometry::IcpOdometry;
use super::lio::LioOdometry;
use super::pose::{ImuSample, Pose, TimedPoint};
use crate::cloud::LidarPoint;
use glam::Vec3;

#[derive(Debug, Clone, PartialEq)]
pub struct HandheldConfig {
    /// Duration of one registration frame (s).
    pub frame_duration: f64,
    /// How long the sensor must be held still at the start (s).
    pub init_duration: f64,
    /// Points closer than this are dropped (removes the operator's hand/body).
    pub min_range: f32,
    pub max_range: f32,
    /// Voxel size of the registration map.
    pub map_voxel_size: f32,
    /// Voxel size used to thin the frame before ICP.
    pub source_voxel_size: f32,
    pub max_points_per_voxel: usize,
    /// Initial ICP correspondence threshold (adapted as tracking runs).
    pub initial_threshold: f32,
    /// Keep at most this many points in the output cloud.
    pub max_output_points: usize,
    /// Use the IMU: the gyro for prediction and deskewing (turn off to compare).
    pub use_imu: bool,
    /// With the IMU on, track with the lidar-inertial filter (gyro and accelerometer)
    /// instead of gyro-aided scan matching. Off by default while it is checked on more
    /// real scans: it used to run away on them, because it trusted the L2's gyro too much
    /// (see `LioTuning::gyro_bias_cov`).
    pub lidar_inertial: bool,
    /// Deskew points within each frame.
    pub deskew: bool,
    /// Position of the lidar origin in the IMU frame (m). The L2's axes coincide; this is
    /// the offset Unitree publishes for it.
    pub lidar_in_imu: Vec3,
    /// Added to IMU timestamps to line them up with the point timestamps (s).
    pub imu_time_offset: f64,
}

impl Default for HandheldConfig {
    fn default() -> Self {
        Self {
            frame_duration: 0.1,
            init_duration: 1.0,
            min_range: 0.5,
            max_range: 40.0,
            map_voxel_size: 0.3,
            source_voxel_size: 0.15,
            max_points_per_voxel: 20,
            initial_threshold: 1.0,
            max_output_points: 40_000_000,
            use_imu: true,
            lidar_inertial: false,
            deskew: true,
            lidar_in_imu: Vec3::new(0.007698, 0.014655, -0.00667),
            imu_time_offset: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HandheldPhase {
    #[default]
    Initializing,
    Tracking,
}

/// Everything a finished handheld scan produced.
#[derive(Debug, Clone, Default)]
pub struct OdometryOutput {
    /// Registered points in the world frame.
    pub points: Vec<LidarPoint>,
    /// For each point, the index into `trajectory` of the frame it was measured in.
    pub point_frames: Vec<u32>,
    /// Lidar positions, one per frame.
    pub trajectory: Vec<Vec3>,
    pub status: HandheldStatus,
}

#[derive(Debug, Clone, PartialEq)]
pub struct HandheldStatus {
    pub phase: HandheldPhase,
    pub frames_processed: usize,
    pub frames_degraded: usize,
    pub last_correspondences: usize,
    pub last_iterations: usize,
    pub last_rmse: f32,
    pub imu_samples: usize,
    /// False if IMU timestamps do not overlap the point timestamps.
    pub imu_in_sync: bool,
    pub gyro_bias: Vec3,
    /// The sensor was moving while the filter initialized (it should be held still).
    pub started_moving: bool,
    /// The lidar was tilted more than 45° from upright (dome up) at the start.
    pub tilted: bool,
    /// Tracking is lost right now (the last frames didn't register); points are held back
    /// until it locks on again.
    pub lost: bool,
    pub distance_travelled: f32,
    pub map_voxels: usize,
    pub output_points: usize,
    pub pose: Pose,
}

impl Default for HandheldStatus {
    fn default() -> Self {
        Self {
            phase: HandheldPhase::Initializing,
            frames_processed: 0,
            frames_degraded: 0,
            last_correspondences: 0,
            last_iterations: 0,
            last_rmse: 0.0,
            started_moving: false,
            tilted: false,
            lost: false,
            imu_samples: 0,
            imu_in_sync: true,
            gyro_bias: Vec3::ZERO,
            distance_travelled: 0.0,
            map_voxels: 0,
            output_points: 0,
            pose: Pose::IDENTITY,
        }
    }
}

/// Handheld odometry: lidar-inertial when `use_imu` is set, lidar-only otherwise.
pub enum HandheldOdometry {
    Lio(Box<LioOdometry>),
    Icp(Box<IcpOdometry>),
}

macro_rules! delegate {
    ($self:ident, $o:ident => $e:expr) => {
        match $self {
            HandheldOdometry::Lio($o) => $e,
            HandheldOdometry::Icp($o) => $e,
        }
    };
}

impl HandheldOdometry {
    pub fn new(config: HandheldConfig) -> Self {
        if config.use_imu && config.lidar_inertial {
            HandheldOdometry::Lio(Box::new(LioOdometry::new(config)))
        } else {
            HandheldOdometry::Icp(Box::new(IcpOdometry::new(config)))
        }
    }

    pub fn config(&self) -> &HandheldConfig {
        delegate!(self, o => o.config())
    }
    pub fn status(&self) -> &HandheldStatus {
        delegate!(self, o => o.status())
    }
    /// Registered points in the world frame (gravity aligned, origin = start position).
    pub fn output(&self) -> &[LidarPoint] {
        delegate!(self, o => o.output())
    }
    /// Lidar positions, one per frame.
    pub fn trajectory(&self) -> &[Vec3] {
        delegate!(self, o => o.trajectory())
    }
    /// Lidar poses (lidar → world) with their timestamps, one per frame.
    pub fn poses(&self) -> &[(f64, Pose)] {
        delegate!(self, o => o.poses())
    }
    pub fn into_parts(self) -> OdometryOutput {
        delegate!(self, o => o.into_parts())
    }
    pub fn map_points(&self) -> Vec<Vec3> {
        delegate!(self, o => o.map_points())
    }
    pub fn add_points(&mut self, points: &[TimedPoint]) {
        delegate!(self, o => o.add_points(points))
    }
    pub fn add_imu(&mut self, imu: &ImuSample) {
        delegate!(self, o => o.add_imu(imu))
    }
    /// Processes every complete frame available. Returns the number of frames processed.
    pub fn process(&mut self) -> usize {
        self.fall_back_if_no_imu();
        delegate!(self, o => o.process())
    }
    /// Processes whatever is left (end of scan).
    pub fn flush(&mut self) {
        self.fall_back_if_no_imu();
        delegate!(self, o => o.flush())
    }

    /// If no IMU data turned up during the hold-still phase, switch to lidar-only tracking.
    fn fall_back_if_no_imu(&mut self) {
        if let HandheldOdometry::Lio(lio) = self {
            if lio.status().phase == HandheldPhase::Initializing && lio.wants_fallback() {
                let mut icp = IcpOdometry::new(HandheldConfig { use_imu: false, ..lio.config().clone() });
                icp.add_points(&lio.take_pending());
                *self = HandheldOdometry::Icp(Box::new(icp));
            }
        }
    }
}
