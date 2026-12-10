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

    /// Unsigned distance from `p` to the box surface.
    pub fn distance(&self, p: Vec3) -> f32 {
        let c = (self.lo + self.hi) / 2.0;
        let h = (self.hi - self.lo) / 2.0;
        let q = (p - c).abs() - h;
        let outside = q.max(Vec3::ZERO).length();
        let inside = q.max_element().min(0.0);
        (outside + inside).abs()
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
                (Aabb::new([2.6, 0.3, -0.8], [4.0, 1.2, -0.05]), 60.0),    // table
                (Aabb::new([1.75, 1.35, -0.8], [2.25, 1.85, 1.0]), 180.0), // pillar
                (Aabb::new([-2.9, 1.8, -0.8], [-1.6, 2.9, 1.2]), 90.0),    // cabinet
                (Aabb::new([3.6, -2.9, -0.8], [4.9, -2.2, 1.6]), 120.0),   // shelf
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

    /// Distance from `p` to the nearest surface (walls, floor, ceiling or furniture).
    pub fn distance(&self, p: Vec3) -> f32 {
        let q = p - self.room.lo;
        let r = self.room.hi - p;
        let mut d = q.min_element().min(r.min_element()).abs();
        for (b, _) in &self.boxes {
            d = d.min(b.distance(p));
        }
        d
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

/// Realistic handheld motion: held still for `still_time`, then walked slowly around a loop
/// in the default scene with footstep bob, sway, hand tremor and turns to look around.
pub fn walking_pose(t: f64, still_time: f64) -> Pose {
    let tau = (t - still_time).max(0.0);
    let ramp = if tau < 1.5 {
        let u = tau / 1.5;
        u * u * (3.0 - 2.0 * u)
    } else {
        1.0
    } as f32;
    // Walk an ellipse (≈ 9.3 m around, starting at the origin) at ≈ 0.55 m/s.
    let s = 0.55 * (tau - 0.75 * (1.0 - (-tau / 0.75).exp())); // smooth start
    let w = (2.0 * std::f64::consts::PI / 9.3) * s;
    let path = Vec3::new(1.8 * w.sin() as f32, -1.1 * (1.0 - w.cos()) as f32, 0.0);
    let heading = (-1.1 * w.sin()).atan2(1.8 * w.cos()) as f32; // tangent of the ellipse
    let tf = tau as f32;
    let step = 1.8f32; // steps per second
                       // Smooth vertical bob, twice per stride (a real gait has no velocity jumps).
    let bob = -0.009 * (2.0 * PI * step * tf).cos();
    let sway = 0.012 * (PI * step * tf).sin();
    let side = Vec3::new(-heading.sin(), heading.cos(), 0.0);
    let p = path + (side * sway + Vec3::Z * bob) * ramp;
    // Look around: the sensor yaws ±40° about the walking direction, with a slow nod and
    // tremor (incommensurate 6–11 Hz components, ≈ 0.15°).
    let tremor = |f1: f32, f2: f32, f3: f32| {
        0.0012 * (2.0 * PI * f1 * tf).sin()
            + 0.0009 * (2.0 * PI * f2 * tf + 1.3).sin()
            + 0.0007 * (2.0 * PI * f3 * tf + 2.1).sin()
    };
    let yaw = (heading + 0.7 * (0.35 * tf).sin()) * ramp + tremor(6.3, 8.9, 11.4);
    let pitch = (0.08 * (0.5 * tf).sin() + 0.012 * (2.0 * PI * step * tf).sin()) * ramp + tremor(7.1, 9.7, 10.3);
    let roll = (0.05 * (0.4 * tf + 1.0).sin() + 0.01 * (PI * step * tf).sin()) * ramp + tremor(6.7, 8.3, 12.1);
    let q = Quat::from_axis_angle(Vec3::Z, yaw)
        * Quat::from_axis_angle(Vec3::Y, pitch)
        * Quat::from_axis_angle(Vec3::X, roll);
    Pose::new(q.normalize(), p)
}

/// Sensor imperfections for simulation. The defaults roughly match an L2: ±2 cm range
/// accuracy, a consumer-grade 6-axis IMU 1.7 cm from the optical centre.
#[derive(Debug, Clone, Copy)]
pub struct SimNoise {
    /// Range noise: standard deviation (m), Gaussian.
    pub range_sigma: f32,
    /// Additional range noise per metre of distance.
    pub range_sigma_per_m: f32,
    /// Gyro white noise per sample (rad/s) and constant bias.
    pub gyro_sigma: f32,
    pub gyro_bias: Vec3,
    /// Accelerometer white noise per sample (m/s²) and constant bias.
    pub accel_sigma: f32,
    pub accel_bias: Vec3,
    /// Position of the IMU in the lidar frame (m).
    pub imu_offset: Vec3,
}

impl SimNoise {
    /// Nearly ideal sensor (for protocol tests).
    pub const IDEAL: SimNoise = SimNoise {
        range_sigma: 0.003,
        range_sigma_per_m: 0.0,
        gyro_sigma: 0.0006,
        gyro_bias: Vec3::ZERO,
        accel_sigma: 0.0,
        accel_bias: Vec3::ZERO,
        imu_offset: Vec3::ZERO,
    };
}

impl Default for SimNoise {
    fn default() -> Self {
        Self {
            range_sigma: 0.01,
            range_sigma_per_m: 0.001,
            gyro_sigma: 0.004,
            gyro_bias: Vec3::new(0.004, -0.006, 0.003),
            accel_sigma: 0.04,
            accel_bias: Vec3::new(0.05, -0.03, 0.04),
            // Unitree's IMU→lidar extrinsic puts the lidar origin at (7.7, 14.7, −6.7) mm in
            // the IMU frame, so the IMU sits at the negative of that in the lidar frame.
            imu_offset: Vec3::new(-0.007698, -0.014655, 0.00667),
        }
    }
}

/// Standard normal sample (Box–Muller).
pub fn gaussian(rng: &mut SplitMix64) -> f32 {
    let u1 = rng.next_unit().max(1e-12);
    let u2 = rng.next_unit();
    ((-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()) as f32
}

/// Rotation rate of the L2's scanning head (circumferential scan frequency, Hz).
pub const HEAD_RATE_HZ: f64 = 5.55;

pub struct FakeLidar {
    pub scene: Scene,
    rng: SplitMix64,
    seq: u32,
    theta: f32,
    /// Lidar clock (seconds) when the simulation started.
    pub clock_offset: f64,
    pub noise: SimNoise,
}

impl FakeLidar {
    pub fn new(seed: u64) -> Self {
        Self {
            scene: Scene::default(),
            rng: SplitMix64::new(seed),
            seq: 0,
            theta: 0.0,
            clock_offset: 0.0,
            noise: SimNoise::IDEAL,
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
        // Like the real L2: each packet is one mirror sweep in elevation (−7°…90°, 216 per
        // second) while the head turns at 5.55 Hz, so consecutive packets are ~9° apart and a
        // 0.1 s frame covers only about half the circle. 216 / 5.55 is not a whole number,
        // so the sweeps interleave from one turn to the next (the non-repetitive pattern).
        let angle_min = -0.12 + self.rng.next_unit() as f32 * 0.01;
        let angle_increment = (PI / 2.0 + 0.12) / N as f32;
        let turn = (2.0 * std::f64::consts::PI * HEAD_RATE_HZ * duration) as f32;
        self.theta = (self.theta + turn) % (2.0 * PI);
        let h_step = turn / N as f32;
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
                let sigma = self.noise.range_sigma + self.noise.range_sigma_per_m * range;
                let noisy = range + gaussian(&mut self.rng) * sigma;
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

    /// One IMU packet at simulation time `t`, consistent with `pose` (the IMU sits at
    /// `noise.imu_offset` in the lidar frame, with the same axes).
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
        let n = self.noise;
        let mut white =
            |sigma: f32| Vec3::new(gaussian(&mut self.rng), gaussian(&mut self.rng), gaussian(&mut self.rng)) * sigma;
        let gyro = axis * angle / (2.0 * h) as f32 + n.gyro_bias + white(n.gyro_sigma);
        // Acceleration of the IMU point by finite differences (includes the lever-arm terms).
        let dt = 0.002;
        let imu_at = |s: f64| {
            let p = pose(s);
            p.translation + p.rotation * n.imu_offset
        };
        let a = (imu_at(t + dt) - 2.0 * imu_at(t) + imu_at(t - dt)) / (dt * dt) as f32;
        let q = pose(t).rotation;
        let accel = q.inverse() * (a + Vec3::new(0.0, 0.0, 9.81)) + n.accel_bias + white(n.accel_sigma);

        let mut payload = Vec::with_capacity(56);
        self.info(&mut payload, 56, t);
        for v in [q.w, q.x, q.y, q.z, gyro.x, gyro.y, gyro.z, accel.x, accel.y, accel.z] {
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
