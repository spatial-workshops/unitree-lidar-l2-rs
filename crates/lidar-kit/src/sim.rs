//! A simulated L2: ray-casts a synthetic room and encodes the results as real L2 packets
//! (point data, IMU, version, ACK). Used by the `l2sim` tool to exercise the whole pipeline
//! without hardware, and by tests.

use crate::demo::SplitMix64;
use crate::odometry::{quat_angle, Pose};
use crate::protocol::{make_packet, packet_type, LidarPointPacket};
use glam::{Quat, Vec3};
use std::f32::consts::PI;

/// Axis-aligned box.
#[derive(Debug, Clone, Copy)]
pub struct Aabb {
    pub lo: Vec3,
    pub hi: Vec3,
}

impl Aabb {
    pub const fn new(lo: [f32; 3], hi: [f32; 3]) -> Self {
        Self { lo: Vec3::from_array(lo), hi: Vec3::from_array(hi) }
    }

    /// Ray/box hit distance from outside (slab method).
    pub fn hit(&self, o: Vec3, d: Vec3) -> Option<f32> {
        let inv = d.recip();
        let (t1, t2) = ((self.lo - o) * inv, (self.hi - o) * inv);
        let tmin = t1.min(t2).max_element();
        let tmax = t1.max(t2).min_element();
        if tmax < tmin.max(0.0) {
            return None;
        }
        (tmin > 0.0).then_some(tmin)
    }
}

/// A room with some furniture; the sensor sits inside it.
#[derive(Debug, Clone)]
pub struct Scene {
    pub room: Aabb,
    pub boxes: Vec<(Aabb, f32)>, // box, reflectivity
}

impl Default for Scene {
    /// Roughly the demo room: 8 x 6 x 3 m, lidar 0.8 m above the floor.
    fn default() -> Self {
        Self {
            room: Aabb::new([-3.0, -3.0, -0.8], [5.0, 3.0, 2.2]),
            boxes: vec![
                (Aabb::new([1.5, -1.0, -0.8], [3.0, 0.0, -0.05]), 60.0), // table
                (Aabb::new([1.75, 1.35, -0.8], [2.25, 1.85, 1.0]), 180.0), // pillar
                (Aabb::new([-2.9, 1.8, -0.8], [-1.6, 2.9, 1.2]), 90.0),  // cabinet
                (Aabb::new([3.6, -2.9, -0.8], [4.9, -2.2, 1.6]), 120.0), // shelf
            ],
        }
    }
}

impl Scene {
    /// Distance and reflectivity of the first surface hit from inside the room.
    pub fn cast(&self, o: Vec3, d: Vec3) -> Option<(f32, f32)> {
        let inv = d.recip();
        let (t1, t2) = ((self.room.lo - o) * inv, (self.room.hi - o) * inv);
        let mut best = (t1.max(t2).min_element(), 40.0);
        for (b, reflect) in &self.boxes {
            if let Some(t) = b.hit(o, d) {
                if t < best.0 {
                    best = (t, *reflect);
                }
            }
        }
        (best.0.is_finite() && best.0 > 0.0).then_some(best)
    }
}

/// Sensor motion for handheld simulation: held still for `still_time`, then a slow loop.
pub fn handheld_pose(t: f64, still_time: f64) -> Pose {
    let tau = (t - still_time).max(0.0) as f32;
    let ramp = if tau < 1.0 { tau * tau * (3.0 - 2.0 * tau) } else { 1.0 };
    let p = Vec3::new(1.2 * (0.25 * tau).sin(), 0.8 * (1.0 - (0.2 * tau).cos()), 0.08 * (0.9 * tau).sin()) * ramp;
    let yaw = 0.9 * (0.3 * tau).sin() * ramp;
    let pitch = 0.1 * (0.7 * tau).sin() * ramp;
    let roll = 0.08 * (0.9 * tau).sin() * ramp;
    let q = Quat::from_axis_angle(Vec3::Z, yaw)
        * Quat::from_axis_angle(Vec3::Y, pitch)
        * Quat::from_axis_angle(Vec3::X, roll);
    Pose::new(q.normalize(), p)
}

pub struct FakeLidar {
    pub scene: Scene,
    rng: SplitMix64,
    seq: u32,
    theta: f32,
    /// Lidar clock (seconds) when the simulation started.
    pub clock_offset: f64,
    pub gyro_bias: Vec3,
}

impl FakeLidar {
    pub fn new(seed: u64) -> Self {
        Self {
            scene: Scene::default(),
            rng: SplitMix64::new(seed),
            seq: 0,
            theta: 0.0,
            clock_offset: 0.0,
            gyro_bias: Vec3::ZERO,
        }
    }

    fn info(&mut self, payload: &mut Vec<u8>, payload_size: u32, t: f64) {
        let lidar_t = self.clock_offset + t;
        self.seq = self.seq.wrapping_add(1);
        for v in [self.seq, payload_size, lidar_t.floor() as u32, (lidar_t.fract() * 1e9) as u32] {
            payload.extend_from_slice(&v.to_le_bytes());
        }
    }

    /// One 3D point packet (300 samples) starting at simulation time `t`, `duration` seconds
    /// long, seen from `pose` (sensor → world).
    pub fn point_packet(&mut self, t: f64, duration: f64, pose: impl Fn(f64) -> Pose) -> Vec<u8> {
        const N: usize = LidarPointPacket::MAX_POINTS;
        // Each packet is one sweep in elevation (−7°…90°) at a slowly turning azimuth, with
        // a random offset so the pattern never repeats (like the real L2).
        let angle_min = -0.12 + self.rng.next_unit() as f32 * 0.01;
        let angle_increment = (PI / 2.0 + 0.12) / N as f32;
        self.theta = (self.theta + 2.399_963 + self.rng.next_unit() as f32 * 0.02) % (2.0 * PI);
        let h_step = 0.0015f32;
        let time_increment = (duration / N as f64) as f32;

        let mut ranges = [0u16; N];
        let mut intensities = [0u8; N];
        for j in 0..N {
            let alpha = angle_min + j as f32 * angle_increment;
            let theta = self.theta + j as f32 * h_step;
            // Inverse of the ideal-calibration conversion in `for_each_point`.
            let dir = Vec3::new(-theta.sin() * alpha.cos(), theta.cos() * alpha.cos(), alpha.sin());
            let p = pose(t + j as f64 * time_increment as f64);
            if let Some((range, reflect)) = self.scene.cast(p.translation, p.rotation * dir) {
                let noisy = range + (self.rng.next_unit() as f32 - 0.5) * 0.01;
                if noisy > 0.05 && noisy < 60.0 {
                    ranges[j] = (noisy * 1000.0).round() as u16;
                    intensities[j] = (reflect + (self.rng.next_unit() as f32 - 0.5) * 20.0).clamp(0.0, 255.0) as u8;
                }
            }
        }

        let mut payload = Vec::with_capacity(1020);
        self.info(&mut payload, 1020, t);
        // LidarInsideState
        payload.extend_from_slice(&100u32.to_le_bytes());
        payload.extend_from_slice(&100u32.to_le_bytes());
        for v in [0.002f32, 0.0, 0.0, 41.5, 120.0, 30.0, 38.2] {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        // Ideal calibration: no offsets, ranges in millimetres.
        for v in [0.0f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.001] {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        for v in [self.theta, h_step, 0.1, 0.05, 60.0, angle_min, angle_increment, time_increment] {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        payload.extend_from_slice(&(N as u32).to_le_bytes());
        for r in ranges {
            payload.extend_from_slice(&r.to_le_bytes());
        }
        payload.extend_from_slice(&intensities);
        make_packet(packet_type::POINT_DATA, &payload)
    }

    /// One IMU packet at simulation time `t`, consistent with `pose`.
    pub fn imu_packet(&mut self, t: f64, pose: impl Fn(f64) -> Pose) -> Vec<u8> {
        let h = 1e-3;
        let (qa, qb) = (pose(t - h).rotation, pose(t + h).rotation);
        let dq = (qa.inverse() * qb).normalize();
        let angle = quat_angle(dq);
        let axis = if angle > 1e-9 {
            let (axis, _) = dq.to_axis_angle();
            axis * if dq.w < 0.0 { -1.0 } else { 1.0 }
        } else {
            Vec3::Z
        };
        let noise = |rng: &mut SplitMix64| (rng.next_unit() as f32 - 0.5) * 0.002;
        let gyro = axis * angle / (2.0 * h) as f32
            + self.gyro_bias
            + Vec3::new(noise(&mut self.rng), noise(&mut self.rng), noise(&mut self.rng));
        let dt = 0.01;
        let (p0, p1, p2) = (pose(t - dt).translation, pose(t).translation, pose(t + dt).translation);
        let a = (p2 - 2.0 * p1 + p0) / (dt * dt) as f32;
        let accel = pose(t).rotation.inverse() * (a + Vec3::new(0.0, 0.0, 9.81));
        let q = pose(t).rotation;

        let mut payload = Vec::with_capacity(56);
        self.info(&mut payload, 56, t);
        for v in [q.x, q.y, q.z, q.w, gyro.x, gyro.y, gyro.z, accel.x, accel.y, accel.z] {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        make_packet(packet_type::IMU_DATA, &payload)
    }

    pub fn version_packet(&self) -> Vec<u8> {
        let mut payload = vec![0u8; 80];
        payload[..8].copy_from_slice(&[1, 0, 0, 0, 2, 0, 9, 9]);
        payload[8..14].copy_from_slice(b"L2-SIM");
        payload[32..40].copy_from_slice(b"20250101");
        make_packet(packet_type::VERSION, &payload)
    }

    pub fn ack_packet(command_type: u32, command_value: u32) -> Vec<u8> {
        let mut payload = Vec::with_capacity(16);
        for v in [packet_type::USER_COMMAND, command_type, command_value, 1] {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        make_packet(packet_type::ACK, &payload)
    }
}
