//! Handheld motion correction: a lidar-inertial Kalman filter (default), lidar-only ICP,
//! and the voxel map they share (see [`HandheldOdometry`]).

mod gyro;
mod handheld;
mod icp;
mod icp_odometry;
pub(crate) mod linalg;
mod lio;
mod mapper;
mod pose;
mod quality;
mod voxel_map;

pub use gyro::GyroIntegrator;
pub use handheld::{HandheldConfig, HandheldOdometry, HandheldPhase, HandheldStatus, OdometryOutput};
pub use icp::{register, solve6, IcpResult};
pub use icp_odometry::IcpOdometry;
pub use lio::{LioOdometry, LioTuning, MAX_SPEED, START_MOTION_THRESHOLD};
pub use mapper::{HandheldMapper, MapperResult, MapperSnapshot};
pub use pose::{quat_angle, quat_exp, rotation_between, ImuSample, Pose, TimedPoint};
pub use quality::{surface_thickness, SurfaceThickness};
pub use voxel_map::{voxel_downsample, VoxelMap};
