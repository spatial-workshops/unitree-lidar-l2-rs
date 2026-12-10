//! Wire protocol of the Unitree L2 4D LiDAR.
//!
//! Derived from `unitree_lidar_protocol.h` / `unitree_lidar_utilities.h` in
//! <https://github.com/unitreerobotics/unilidar_sdk2> (SDK 2.0.x). Every packet is
//!
//! ```text
//! FrameHeader (12 bytes) | payload | FrameTail (12 bytes)
//! ```
//!
//! - FrameHeader: `55 AA 05 0A`, u32 packet_type, u32 packet_size (whole packet)
//! - FrameTail: u32 crc32(payload), u32 msg_type_check, 2 reserved bytes, `00 FF`
//!
//! All multi-byte values are little-endian. See `docs/protocol.md`.

use crate::cloud::LidarPoint;
use crate::odometry::TimedPoint;

pub const HEADER_MAGIC: [u8; 4] = [0x55, 0xAA, 0x05, 0x0A];
pub const TAIL_MAGIC: [u8; 2] = [0x00, 0xFF];
pub const HEADER_SIZE: usize = 12;
pub const TAIL_SIZE: usize = 12;
/// Largest packet the parser accepts (the 2D scan packet is 5,528 bytes).
pub const MAX_PACKET_SIZE: usize = 16 * 1024;

/// Factory network configuration.
pub const DEFAULT_LIDAR_IP: &str = "192.168.1.62";
pub const DEFAULT_HOST_IP: &str = "192.168.1.2";
pub const DEFAULT_LIDAR_PORT: u16 = 6101;
pub const DEFAULT_HOST_PORT: u16 = 6201;

/// `packet_type` values.
pub mod packet_type {
    pub const USER_COMMAND: u32 = 100;
    pub const ACK: u32 = 101;
    pub const POINT_DATA: u32 = 102;
    pub const POINT_DATA_2D: u32 = 103;
    pub const IMU_DATA: u32 = 104;
    pub const VERSION: u32 = 105;
    pub const TIME_STAMP: u32 = 106;
    pub const WORK_MODE_CONFIG: u32 = 107;
    pub const IP_ADDRESS_CONFIG: u32 = 108;
    pub const MAC_ADDRESS_CONFIG: u32 = 109;
}

/// `cmd_type` values for a user command packet (type 100).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum UserCommand {
    Reset = 1,
    /// value 0 = start rotating, value 1 = standby (motor stops)
    Standby = 2,
    VersionGet = 3,
    Latency = 4,
    ConfigReset = 5,
    ConfigGet = 6,
    ConfigAutoStandby = 7,
}

const CRC_TABLE: [u32; 256] = {
    let mut table = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 { 0xEDB8_8320 ^ (c >> 1) } else { c >> 1 };
            k += 1;
        }
        table[i] = c;
        i += 1;
    }
    table
};

/// CRC-32 (IEEE 802.3, reflected, poly 0xEDB88320), identical to the SDK's `crc32`.
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in bytes {
        crc = CRC_TABLE[((crc ^ b as u32) & 0xFF) as usize] ^ (crc >> 8);
    }
    !crc
}

/// Wraps a payload in a header and tail, as the SDK does when it talks to the lidar.
pub fn make_packet(packet_type: u32, payload: &[u8]) -> Vec<u8> {
    let size = (HEADER_SIZE + payload.len() + TAIL_SIZE) as u32;
    let mut out = Vec::with_capacity(size as usize);
    out.extend_from_slice(&HEADER_MAGIC);
    out.extend_from_slice(&packet_type.to_le_bytes());
    out.extend_from_slice(&size.to_le_bytes());
    out.extend_from_slice(payload);
    out.extend_from_slice(&crc32(payload).to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes()); // msg_type_check
    out.extend_from_slice(&[0, 0]); // reserved
    out.extend_from_slice(&TAIL_MAGIC);
    out
}

/// A user control command packet (32 bytes).
pub fn user_command_packet(command: UserCommand, value: u32) -> Vec<u8> {
    let mut payload = Vec::with_capacity(8);
    payload.extend_from_slice(&(command as u32).to_le_bytes());
    payload.extend_from_slice(&value.to_le_bytes());
    make_packet(packet_type::USER_COMMAND, &payload)
}

pub fn start_rotation_packet() -> Vec<u8> {
    user_command_packet(UserCommand::Standby, 0)
}
pub fn stop_rotation_packet() -> Vec<u8> {
    user_command_packet(UserCommand::Standby, 1)
}
pub fn reset_packet() -> Vec<u8> {
    user_command_packet(UserCommand::Reset, 1)
}
pub fn version_request_packet() -> Vec<u8> {
    user_command_packet(UserCommand::VersionGet, 0)
}

/// The lidar's work mode (packet type 107), a bit field stored on the lidar. The factory
/// setting is 0: standard FOV, 3D, IMU on, Ethernet, spin up on power-on. A new mode takes
/// effect after a reset ([`reset_packet`]), as in Unitree's examples.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct WorkMode(pub u32);

impl WorkMode {
    pub const WIDE_FOV: u32 = 1 << 0;
    pub const MODE_2D: u32 = 1 << 1;
    pub const IMU_OFF: u32 = 1 << 2;
    /// Serial instead of Ethernet: never set from this app, or the lidar goes silent on UDP.
    pub const SERIAL: u32 = 1 << 3;
    pub const STANDBY_ON_POWER_UP: u32 = 1 << 4;

    /// Ethernet, 3D, with the given options.
    pub fn new(wide_fov: bool, imu: bool, spin_on_power_up: bool) -> Self {
        let mut m = 0;
        if wide_fov {
            m |= Self::WIDE_FOV;
        }
        if !imu {
            m |= Self::IMU_OFF;
        }
        if !spin_on_power_up {
            m |= Self::STANDBY_ON_POWER_UP;
        }
        Self(m)
    }
    pub fn wide_fov(self) -> bool {
        self.0 & Self::WIDE_FOV != 0
    }
    pub fn imu(self) -> bool {
        self.0 & Self::IMU_OFF == 0
    }
    pub fn spin_on_power_up(self) -> bool {
        self.0 & Self::STANDBY_ON_POWER_UP == 0
    }
    pub fn describe(self) -> String {
        format!(
            "{} FOV, {}, IMU {}, {}, {} on power-up",
            if self.wide_fov() { "wide (192°)" } else { "standard (180°)" },
            if self.0 & Self::MODE_2D != 0 { "2D" } else { "3D" },
            if self.imu() { "on" } else { "off" },
            if self.0 & Self::SERIAL != 0 { "serial" } else { "Ethernet" },
            if self.spin_on_power_up() { "spin up" } else { "standby" },
        )
    }
}

pub fn work_mode_packet(mode: WorkMode) -> Vec<u8> {
    make_packet(packet_type::WORK_MODE_CONFIG, &mode.0.to_le_bytes())
}

// ---------------------------------------------------------------------------
// Decoded packets
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LidarDataInfo {
    pub seq: u32,
    pub payload_size: u32,
    pub stamp_sec: u32,
    pub stamp_nsec: u32,
}

impl LidarDataInfo {
    /// Packet time on the lidar's clock, in seconds.
    pub fn timestamp(&self) -> f64 {
        self.stamp_sec as f64 + self.stamp_nsec as f64 / 1e9
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LidarInsideState {
    pub sys_rotation_period: u32,
    pub com_rotation_period: u32,
    pub dirty_index: f32,
    pub packet_lost_up: f32,
    pub packet_lost_down: f32,
    pub apd_temperature: f32,
    pub apd_voltage: f32,
    pub laser_voltage: f32,
    pub imu_temperature: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LidarCalibration {
    /// m
    pub a_axis_dist: f32,
    /// m
    pub b_axis_dist: f32,
    /// rad
    pub theta_angle_bias: f32,
    /// rad
    pub alpha_angle_bias: f32,
    /// rad
    pub beta_angle: f32,
    /// rad
    pub xi_angle: f32,
    /// mm
    pub range_bias: f32,
    pub range_scale: f32,
}

/// One 3D point-data packet: up to 300 range samples of a single scan line.
#[derive(Debug, Clone, PartialEq)]
pub struct LidarPointPacket {
    pub info: LidarDataInfo,
    pub state: LidarInsideState,
    pub calibration: LidarCalibration,
    pub com_horizontal_angle_start: f32,
    pub com_horizontal_angle_step: f32,
    pub scan_period: f32,
    pub range_min: f32,
    pub range_max: f32,
    pub angle_min: f32,
    pub angle_increment: f32,
    pub time_increment: f32,
    pub ranges: Vec<u16>,
    pub intensities: Vec<u8>,
}

impl LidarPointPacket {
    pub const MAX_POINTS: usize = 300;
    /// 12 header + 1020 payload + 12 tail.
    pub const PACKET_SIZE: usize = 1044;

    pub fn point_count(&self) -> usize {
        self.ranges.len()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LidarImuPacket {
    pub info: LidarDataInfo,
    /// Orientation as sent, w first: (w, x, y, z) (verified on a real L2 against gravity).
    pub quaternion: [f32; 4],
    /// rad/s
    pub angular_velocity: [f32; 3],
    /// m/s²
    pub linear_acceleration: [f32; 3],
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LidarVersionPacket {
    pub hardware: [u8; 4],
    pub software: [u8; 4],
    pub name: String,
    pub date: String,
}

impl LidarVersionPacket {
    pub fn hardware_string(&self) -> String {
        dotted(&self.hardware)
    }
    pub fn software_string(&self) -> String {
        dotted(&self.software)
    }
}

fn dotted(v: &[u8]) -> String {
    v.iter().map(|b| b.to_string()).collect::<Vec<_>>().join(".")
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LidarAckPacket {
    pub packet_type: u32,
    pub command_type: u32,
    pub command_value: u32,
    pub status: u32,
}

impl LidarAckPacket {
    pub fn succeeded(&self) -> bool {
        self.status == 1
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum LidarPacket {
    Points(LidarPointPacket),
    Imu(LidarImuPacket),
    Version(LidarVersionPacket),
    Ack(LidarAckPacket),
    Other { packet_type: u32, size: usize },
}

// ---------------------------------------------------------------------------
// Decoding
// ---------------------------------------------------------------------------

/// Little-endian reader over a validated packet. Callers check sizes first.
struct ByteReader<'a>(&'a [u8]);

impl ByteReader<'_> {
    fn u8(&self, o: usize) -> u8 {
        self.0[o]
    }
    fn u16(&self, o: usize) -> u16 {
        u16::from_le_bytes([self.0[o], self.0[o + 1]])
    }
    fn u32(&self, o: usize) -> u32 {
        u32::from_le_bytes([self.0[o], self.0[o + 1], self.0[o + 2], self.0[o + 3]])
    }
    fn f32(&self, o: usize) -> f32 {
        f32::from_bits(self.u32(o))
    }
    fn info(&self, o: usize) -> LidarDataInfo {
        LidarDataInfo {
            seq: self.u32(o),
            payload_size: self.u32(o + 4),
            stamp_sec: self.u32(o + 8),
            stamp_nsec: self.u32(o + 12),
        }
    }
    fn string(&self, o: usize, len: usize) -> String {
        let raw = &self.0[o..o + len];
        let end = raw.iter().position(|&b| b == 0).unwrap_or(len);
        String::from_utf8_lossy(&raw[..end]).into_owned()
    }
}

impl LidarPacket {
    /// Decodes one complete, already framed and CRC-checked packet.
    pub fn decode(packet_type: u32, packet: &[u8]) -> LidarPacket {
        let r = ByteReader(packet);
        let size = packet.len();
        let d = HEADER_SIZE; // start of payload

        match packet_type {
            packet_type::POINT_DATA if size >= LidarPointPacket::PACKET_SIZE => {
                let state = LidarInsideState {
                    sys_rotation_period: r.u32(d + 16),
                    com_rotation_period: r.u32(d + 20),
                    dirty_index: r.f32(d + 24),
                    packet_lost_up: r.f32(d + 28),
                    packet_lost_down: r.f32(d + 32),
                    apd_temperature: r.f32(d + 36),
                    apd_voltage: r.f32(d + 40),
                    laser_voltage: r.f32(d + 44),
                    imu_temperature: r.f32(d + 48),
                };
                let calibration = LidarCalibration {
                    a_axis_dist: r.f32(d + 52),
                    b_axis_dist: r.f32(d + 56),
                    theta_angle_bias: r.f32(d + 60),
                    alpha_angle_bias: r.f32(d + 64),
                    beta_angle: r.f32(d + 68),
                    xi_angle: r.f32(d + 72),
                    range_bias: r.f32(d + 76),
                    range_scale: r.f32(d + 80),
                };
                let n = (r.u32(d + 116) as usize).min(LidarPointPacket::MAX_POINTS);
                let ranges_offset = d + 120;
                let intensities_offset = ranges_offset + 2 * LidarPointPacket::MAX_POINTS;
                LidarPacket::Points(LidarPointPacket {
                    info: r.info(d),
                    state,
                    calibration,
                    com_horizontal_angle_start: r.f32(d + 84),
                    com_horizontal_angle_step: r.f32(d + 88),
                    scan_period: r.f32(d + 92),
                    range_min: r.f32(d + 96),
                    range_max: r.f32(d + 100),
                    angle_min: r.f32(d + 104),
                    angle_increment: r.f32(d + 108),
                    time_increment: r.f32(d + 112),
                    ranges: (0..n).map(|j| r.u16(ranges_offset + 2 * j)).collect(),
                    intensities: (0..n).map(|j| r.u8(intensities_offset + j)).collect(),
                })
            }
            packet_type::IMU_DATA if size >= 80 => LidarPacket::Imu(LidarImuPacket {
                info: r.info(d),
                quaternion: [r.f32(d + 16), r.f32(d + 20), r.f32(d + 24), r.f32(d + 28)],
                angular_velocity: [r.f32(d + 32), r.f32(d + 36), r.f32(d + 40)],
                linear_acceleration: [r.f32(d + 44), r.f32(d + 48), r.f32(d + 52)],
            }),
            packet_type::VERSION if size >= 104 => LidarPacket::Version(LidarVersionPacket {
                hardware: [r.u8(d), r.u8(d + 1), r.u8(d + 2), r.u8(d + 3)],
                software: [r.u8(d + 4), r.u8(d + 5), r.u8(d + 6), r.u8(d + 7)],
                name: r.string(d + 8, 24),
                date: r.string(d + 32, 8),
            }),
            packet_type::ACK if size >= 40 => LidarPacket::Ack(LidarAckPacket {
                packet_type: r.u32(d),
                command_type: r.u32(d + 4),
                command_value: r.u32(d + 8),
                status: r.u32(d + 12),
            }),
            _ => LidarPacket::Other { packet_type, size },
        }
    }
}

// ---------------------------------------------------------------------------
// Point conversion
// ---------------------------------------------------------------------------

impl LidarPointPacket {
    /// Calls `body` with each valid point and its time offset (seconds) from the packet stamp.
    ///
    /// Direct port of `parseFromPacketToPointCloud` from the Unitree SDK. Frame: origin at the
    /// centre of the bottom mounting surface, +X opposite the cable outlet, +Z up.
    #[inline]
    pub fn for_each_point(&self, user_min: f32, user_max: f32, mut body: impl FnMut(LidarPoint, f32)) {
        let c = &self.calibration;
        let (sin_beta, cos_beta) = c.beta_angle.sin_cos();
        let (sin_xi, cos_xi) = c.xi_angle.sin_cos();
        let cos_beta_sin_xi = cos_beta * sin_xi;
        let sin_beta_cos_xi = sin_beta * cos_xi;
        let sin_beta_sin_xi = sin_beta * sin_xi;
        let cos_beta_cos_xi = cos_beta * cos_xi;

        let mut alpha = self.angle_min + c.alpha_angle_bias;
        let mut theta = self.com_horizontal_angle_start + c.theta_angle_bias;

        for (j, &raw) in self.ranges.iter().enumerate() {
            let (a_now, t_now) = (alpha, theta);
            alpha += self.angle_increment;
            theta += self.com_horizontal_angle_step;

            let dt = j as f32 * self.time_increment;
            if raw < 1 {
                continue;
            }
            let range = c.range_scale * (raw as f32 + c.range_bias);
            if range < self.range_min || range > self.range_max {
                continue;
            }
            if range < user_min || range > user_max {
                continue;
            }

            let (sin_alpha, cos_alpha) = a_now.sin_cos();
            let (sin_theta, cos_theta) = t_now.sin_cos();

            let a = (-cos_beta_sin_xi + sin_beta_cos_xi * sin_alpha) * range + c.b_axis_dist;
            let b = cos_alpha * cos_xi * range;
            let cz = (sin_beta_sin_xi + cos_beta_cos_xi * sin_alpha) * range;

            body(
                LidarPoint {
                    x: cos_theta * a - sin_theta * b,
                    y: sin_theta * a + cos_theta * b,
                    z: cz + c.a_axis_dist,
                    intensity: self.intensities[j] as f32,
                },
                dt,
            );
        }
    }

    /// Converts the packet's polar samples to Cartesian points in the lidar frame (metres).
    pub fn append_points(&self, out: &mut Vec<LidarPoint>, user_min: f32, user_max: f32) {
        self.for_each_point(user_min, user_max, |p, _| out.push(p));
    }

    /// Appends points with absolute lidar timestamps (packet stamp + per-sample time step),
    /// as needed for motion correction.
    pub fn append_timed_points(&self, out: &mut Vec<TimedPoint>, user_min: f32, user_max: f32) {
        let t0 = self.info.timestamp();
        self.for_each_point(user_min, user_max, |point, dt| out.push(TimedPoint { point, time: t0 + dt as f64 }));
    }

    /// All valid points with the default range limits (0–100 m).
    pub fn points(&self) -> Vec<LidarPoint> {
        self.points_in_range(0.0, 100.0)
    }

    pub fn points_in_range(&self, user_min: f32, user_max: f32) -> Vec<LidarPoint> {
        let mut out = Vec::with_capacity(self.point_count());
        self.append_points(&mut out, user_min, user_max);
        out
    }
}
