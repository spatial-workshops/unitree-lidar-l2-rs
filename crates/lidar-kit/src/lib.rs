//! Device and data layer for the Unitree L2 4D LiDAR.
//!
//! - [`protocol`]: the L2 wire protocol (framing, CRC, packet decoding, polar → XYZ)
//! - [`framer`]: splits a byte stream into validated packets
//! - [`connection`]: UDP socket, receive thread and commands (start/stop motor, …)
//! - [`capture`]: thread-safe live ring buffer, scan accumulation and statistics
//! - [`cloud`]: point / cloud types, bounds and colour-range statistics
//! - [`ply`]: PLY export / import
//! - [`demo`]: a synthetic test cloud
//! - [`filters`]: clean-up filters for finished scans (stray points, smoothing, …)
//! - [`odometry`]: handheld motion correction (gyro integration, voxel map, ICP)
//!
//! Nothing here depends on a GUI, so the crate can be reused by other tools.

pub mod capture;
pub mod cloud;
pub mod connection;
pub mod demo;
pub mod filters;
pub mod framer;
pub mod odometry;
pub mod ply;
pub mod protocol;
pub mod recording;
pub mod sim;

pub use capture::{CaptureBuffer, CaptureStats};
pub use cloud::{BoundingBox, ColorField, LidarPoint, PointCloud, Viewpoints};
pub use connection::{ConnectionConfig, ConnectionError, LidarUdpConnection};
pub use filters::{FilterReport, FilterSettings};
pub use framer::PacketFramer;
pub use protocol::{
    LidarAckPacket, LidarCalibration, LidarDataInfo, LidarImuPacket, LidarInsideState, LidarPacket, LidarPointPacket,
    LidarVersionPacket, WorkMode,
};
