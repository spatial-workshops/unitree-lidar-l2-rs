//! Handheld motion correction: gyro integration, voxel map, ICP, and the odometry pipeline
//! that ties them together (see [`HandheldOdometry`]).

mod gyro;
mod handheld;
mod icp;
mod mapper;
mod pose;
mod voxel_map;

pub use gyro::GyroIntegrator;
pub use handheld::{HandheldConfig, HandheldOdometry, HandheldPhase, HandheldStatus};
pub use icp::{register, solve6, IcpResult};
pub use mapper::{HandheldMapper, MapperResult, MapperSnapshot};
pub use pose::{quat_angle, quat_exp, rotation_between, ImuSample, Pose, TimedPoint};
pub use voxel_map::{voxel_downsample, VoxelMap};
