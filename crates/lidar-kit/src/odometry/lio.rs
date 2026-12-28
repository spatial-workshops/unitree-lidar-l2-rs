//! Tightly coupled lidar-inertial odometry: an iterated error-state Kalman filter in the
//! style of FAST-LIO2 / Point-LIO (the approach Unitree uses for the L2 in
//! `point_lio_unilidar`).
//!
//! State (IMU frame → world): orientation, position, velocity, gyro bias, accelerometer bias;
//! gravity is fixed along world −Z after levelling at the start.
//!
//! Per ~0.1 s frame:
//! 1. **Propagate** the state through every IMU sample (gyro *and* accelerometer), keeping
//!    the intermediate poses.
//! 2. **Deskew**: move each point into the IMU frame at the end of the frame using the pose
//!    at its own timestamp. Because the accelerometer is used, footstep bob and hand jolts
//!    are removed too, not just rotation.
//! 3. **Update**: point-to-plane residuals against planes fitted to the 5 nearest map points
//!    correct the propagated state in an iterated (Gauss–Newton) Kalman update, which also
//!    keeps the IMU biases calibrated.
//! 4. **Map**: the registered frame goes into the output cloud, and its voxel centroids into
//!    the registration map.

// Index loops read most clearly in matrix code.
#![allow(clippy::needless_range_loop)]

use super::gyro::GyroIntegrator;
use super::handheld::{HandheldConfig, HandheldPhase, HandheldStatus, OdometryOutput};
use super::linalg::{identity, mat_vec, mul, mul_t, spd_inverse, sym_eigen3, symmetrize, zeros, Mat};
use super::pose::{rotation_between, ImuSample, Pose, TimedPoint};
use super::voxel_map::{voxel_centroids, VoxelMap};
use crate::cloud::LidarPoint;
use glam::{DMat3, DQuat, DVec3, Quat, Vec3};
use rayon::prelude::*;
use std::collections::VecDeque;

const N: usize = 15;
const ROT: usize = 0;
const POS: usize = 3;
const VEL: usize = 6;
const BG: usize = 9;
const BA: usize = 12;
/// Neighbours per plane fit.
const K: usize = 5;

/// Gyro spread (rad/s) over 0.1 s averages above which the start counts as moving.
pub const START_MOTION_THRESHOLD: f64 = 0.05;

/// Faster than this (m/s) is not a handheld scan: the filter has gone wrong (a jolt, an IMU
/// glitch, a bad match) and tracking is treated as lost.
pub const MAX_SPEED: f64 = 3.0;
/// IMU gaps longer than this (s) are bridged at constant velocity instead of integrating
/// the last reading across them.
const MAX_IMU_GAP: f64 = 0.05;

/// One turn of the L2's scanning head (s): the time it takes to see the whole circle.
const HEAD_TURN: f64 = 0.18;
/// After starting on the move, how long the filter settles before points are kept (s).
const SETTLE_TIME: f64 = 2.0;
/// `LioTuning::gyro_bias_cov` while it settles.
const SETTLING_GYRO_BIAS_COV: f64 = 1e-4;

/// Least spread (m) of a plane's points when lining up two head turns. One turn is sparse: each
/// sweep is a line of points, and a plane through a line can face any way.
const MIN_PLANE_SPREAD: f64 = 0.08;

/// Filter tuning. The defaults suit an L2 carried by hand.

#[derive(Debug, Clone, PartialEq)]
pub struct LioTuning {
    /// Voxel size used to thin each frame before the update (centroids).
    pub scan_voxel: f32,
    /// Registration map resolution (one centroid per voxel).
    pub map_resolution: f32,
    /// Max distance of a neighbour from its fitted plane for the plane to be used (m).
    pub plane_threshold: f32,
    /// Lidar point-to-plane measurement standard deviation (m).
    pub lidar_sigma: f64,
    /// IMU noise (per sample, FAST-LIO convention) and bias random walk.
    pub gyro_cov: f64,
    pub accel_cov: f64,
    pub gyro_bias_cov: f64,
    pub accel_bias_cov: f64,
    pub max_iterations: usize,
}

impl Default for LioTuning {
    fn default() -> Self {
        Self {
            scan_voxel: 0.1,
            map_resolution: 0.25,
            plane_threshold: 0.1,
            lidar_sigma: 0.03,
            // Tuned on a simulation matched to a real L2 (1 kHz IMU with motor vibration,
            // 5.55 Hz head rotation, held upright or on its side).
            gyro_cov: 0.01,
            accel_cov: 0.5,
            // Large on purpose. The L2's gyro error isn't a slowly wandering constant: on two
            // real scans it swung by up to ≈1 rad/s within seconds of turning, and with the
            // lidar at rest it read 0.6 rad/s, then snapped back to 0. Held nearly constant
            // (1e-4), the filter follows the gyro off the map; 0.3 still bent one of the
            // scans by 2 m. From 1 to 30 both scans end where they started.
            gyro_bias_cov: 3.0,
            accel_bias_cov: 1e-4,
            max_iterations: 5,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct State {
    rot: DQuat,
    pos: DVec3,
    vel: DVec3,
    bg: DVec3,
    ba: DVec3,
}

/// The state at the start of one IMU integration step (valid until the next one).
#[derive(Debug, Clone, Copy)]
struct Step {
    t: f64,
    rot: DQuat,
    pos: DVec3,
    vel: DVec3,
    /// Bias-corrected angular rate (body).
    omega: DVec3,
    /// Acceleration (world, gravity removed).
    acc: DVec3,
}

impl Step {
    #[inline]
    fn at(&self, t: f64) -> (DQuat, DVec3) {
        let dt = t - self.t;
        (self.rot * DQuat::from_scaled_axis(self.omega * dt), self.pos + self.vel * dt + 0.5 * self.acc * dt * dt)
    }
}

#[derive(Default, Clone)]
struct Accum {
    hth: [[f64; 6]; 6],
    htr: [f64; 6],
    count: usize,
    sse: f64,
}

impl Accum {
    fn merge(mut self, o: Accum) -> Accum {
        for i in 0..6 {
            for j in 0..6 {
                self.hth[i][j] += o.hth[i][j];
            }
            self.htr[i] += o.htr[i];
        }
        self.count += o.count;
        self.sse += o.sse;
        self
    }
}

pub struct LioOdometry {
    config: HandheldConfig,
    tuning: LioTuning,
    status: HandheldStatus,
    output: Vec<LidarPoint>,
    /// Index into `trajectory` of the frame each output point came from.
    output_frames: Vec<u32>,
    trajectory: Vec<Vec3>,
    poses: Vec<(f64, Pose)>,

    pending: Vec<TimedPoint>,
    imu: VecDeque<ImuSample>,
    init_imu: Vec<ImuSample>,
    /// Latest IMU sample at or before `time` (used for the next step).
    last_imu: Option<ImuSample>,
    accel_scale: f64,
    gravity: DVec3,
    /// Lidar origin in the IMU frame.
    lidar_in_imu: DVec3,

    x: State,
    p: Mat<N>,
    time: f64,
    map: VoxelMap,
    last_position: Vec3,
    /// Set when the hold-still phase ended without IMU data.
    no_imu: bool,
    /// Output is held back until this time after starting on the move.
    settle_until: f64,
    /// State after the last frame that registered well, and its time.
    last_good: State,
    last_good_time: f64,
    /// Consecutive frames that failed to register (tracking lost while > 0).
    lost_frames: usize,
}

#[inline]
fn skew(v: DVec3) -> DMat3 {
    DMat3::from_cols(DVec3::new(0.0, v.z, -v.y), DVec3::new(-v.z, 0.0, v.x), DVec3::new(v.y, -v.x, 0.0))
}

#[inline]
fn set_block(m: &mut Mat<N>, r: usize, c: usize, b: DMat3) {
    for j in 0..3 {
        let col = b.col(j);
        for i in 0..3 {
            m[r + i][c + j] = col[i];
        }
    }
}

#[inline]
fn log_rot(q: DQuat) -> DVec3 {
    let q = if q.w < 0.0 { -q } else { q };
    q.to_scaled_axis()
}

impl LioOdometry {
    pub fn new(config: HandheldConfig) -> Self {
        Self::with_tuning(config, LioTuning::default())
    }

    pub fn with_tuning(config: HandheldConfig, tuning: LioTuning) -> Self {
        let map = VoxelMap::new(tuning.map_resolution, 1);
        let lidar_in_imu = config.lidar_in_imu.as_dvec3();
        Self {
            config,
            tuning,
            status: HandheldStatus::default(),
            output: Vec::new(),
            output_frames: Vec::new(),
            trajectory: Vec::new(),
            poses: Vec::new(),
            pending: Vec::new(),
            imu: VecDeque::new(),
            init_imu: Vec::new(),
            last_imu: None,
            accel_scale: 1.0,
            gravity: DVec3::new(0.0, 0.0, -9.81),
            lidar_in_imu,
            x: State { rot: DQuat::IDENTITY, pos: DVec3::ZERO, vel: DVec3::ZERO, bg: DVec3::ZERO, ba: DVec3::ZERO },
            p: identity::<N>(),
            time: 0.0,
            map,
            last_position: Vec3::ZERO,
            no_imu: false,
            settle_until: f64::NEG_INFINITY,
            last_good: State {
                rot: DQuat::IDENTITY,
                pos: DVec3::ZERO,
                vel: DVec3::ZERO,
                bg: DVec3::ZERO,
                ba: DVec3::ZERO,
            },
            last_good_time: f64::NEG_INFINITY,
            lost_frames: 0,
        }
    }

    pub fn config(&self) -> &HandheldConfig {
        &self.config
    }
    pub fn status(&self) -> &HandheldStatus {
        &self.status
    }
    pub fn output(&self) -> &[LidarPoint] {
        &self.output
    }
    pub fn trajectory(&self) -> &[Vec3] {
        &self.trajectory
    }
    pub fn poses(&self) -> &[(f64, Pose)] {
        &self.poses
    }
    pub fn into_parts(self) -> OdometryOutput {
        OdometryOutput {
            points: self.output,
            point_frames: self.output_frames,
            trajectory: self.trajectory,
            status: self.status,
        }
    }
    pub fn map_points(&self) -> Vec<Vec3> {
        self.map.all_points()
    }

    /// True if initialisation found no IMU data (see [`super::HandheldOdometry`]).
    pub fn wants_fallback(&self) -> bool {
        self.no_imu
    }

    pub fn take_pending(&mut self) -> Vec<TimedPoint> {
        std::mem::take(&mut self.pending)
    }

    // --- Input ---

    pub fn add_points(&mut self, points: &[TimedPoint]) {
        let lo = self.config.min_range * self.config.min_range;
        let hi = self.config.max_range * self.config.max_range;
        self.pending.extend(points.iter().filter(|tp| {
            let d2 = tp.point.position().length_squared();
            d2 >= lo && d2 <= hi
        }));
    }

    pub fn add_imu(&mut self, imu: &ImuSample) {
        self.status.imu_samples += 1;
        let mut s = *imu;
        s.time += self.config.imu_time_offset;
        if self.status.phase == HandheldPhase::Initializing {
            self.init_imu.push(s);
        } else if s.time > self.imu.back().map_or(f64::NEG_INFINITY, |b| b.time) {
            self.imu.push_back(s);
        }
    }

    // --- Processing ---

    pub fn process(&mut self) -> usize {
        let mut processed = 0;
        if self.status.phase == HandheldPhase::Initializing {
            if !self.initialize() {
                return 0;
            }
            processed += 1;
        }
        while let Some(frame_end) = self.next_frame_end() {
            self.process_frame(frame_end);
            processed += 1;
        }
        processed
    }

    pub fn flush(&mut self) {
        self.process();
        if self.status.phase == HandheldPhase::Tracking {
            if let Some(last) = self.pending.last() {
                if last.time > self.time {
                    let t = last.time;
                    self.process_frame(t);
                }
            }
        }
    }

    /// Spread (rad/s) of the gyro readings averaged over `window`-second buckets.
    pub fn window_spread(samples: &[ImuSample], window: f64) -> f64 {
        let Some(t0) = samples.first().map(|s| s.time) else { return 0.0 };
        let mut buckets: Vec<(DVec3, f64)> = Vec::new();
        for s in samples {
            let k = ((s.time - t0) / window) as usize;
            if buckets.len() <= k {
                buckets.resize(k + 1, (DVec3::ZERO, 0.0));
            }
            buckets[k].0 += s.gyro.as_dvec3();
            buckets[k].1 += 1.0;
        }
        let means: Vec<DVec3> = buckets.iter().filter(|b| b.1 >= 3.0).map(|b| b.0 / b.1).collect();
        if means.len() < 2 {
            return 0.0;
        }
        let mean = means.iter().sum::<DVec3>() / means.len() as f64;
        (means.iter().map(|m| (*m - mean).length_squared()).sum::<f64>() / means.len() as f64).sqrt()
    }

    fn initialize(&mut self) -> bool {
        self.pending.sort_by(|a, b| a.time.total_cmp(&b.time));
        let (Some(first), Some(last)) = (self.pending.first().copied(), self.pending.last().copied()) else {
            return false;
        };
        if last.time - first.time < self.config.init_duration {
            return false;
        }
        let window: Vec<ImuSample> =
            self.init_imu.iter().filter(|s| s.time >= first.time - 0.1 && s.time <= last.time).copied().collect();
        let still: &[ImuSample] = &window;
        if still.len() < 10 {
            // No IMU data, or IMU timestamps on another clock than the points: the caller
            // switches to the lidar-only pipeline.
            self.status.imu_in_sync = false;
            self.no_imu = true;
            return false;
        }
        let n = still.len() as f64;
        let gyro = still.iter().map(|s| s.gyro.as_dvec3()).sum::<DVec3>() / n;
        let accel = still.iter().map(|s| s.accel.as_dvec3()).sum::<DVec3>() / n;
        let norm = accel.length();
        // The L2 reports m/s²; accept g units too.
        self.accel_scale = if (0.5..1.5).contains(&norm) { 9.81 } else { 1.0 };
        // Was the sensor actually held still? Judge from the gyro averaged over 0.1 s
        // windows: the L2's IMU picks up strong high-frequency vibration from its motor
        // (≈0.06 rad/s per sample even at rest), while hand and walking motion is slow.
        let moving = Self::window_spread(still, 0.1) > START_MOTION_THRESHOLD;
        self.status.started_moving = moving;
        // The L2 sees the hemisphere above its base; held on its side it sees much less of
        // the room per sweep, and tracking is weaker.
        self.status.tilted = accel.normalize().z < std::f64::consts::FRAC_1_SQRT_2;
        let g = if moving { 9.81 } else { norm * self.accel_scale };
        self.gravity = DVec3::new(0.0, 0.0, -g);
        let rot = rotation_between(accel.as_vec3().normalize(), Vec3::Z).as_dquat();
        let bg = if moving { DVec3::ZERO } else { gyro };
        self.x = State { rot, pos: -(rot * self.lidar_in_imu), vel: DVec3::ZERO, bg, ba: DVec3::ZERO };
        self.last_good = self.x;
        self.last_good_time = last.time;
        self.status.gyro_bias = bg.as_vec3();

        // Initial uncertainty: attitude from gravity is good to ~0.5°, biases less certain.
        // Started on the move, the mean acceleration only roughly points up and the
        // velocity is unknown, so let the first scans correct them.
        let (p_rot, p_vel, p_bg) = if moving { (1e-3, 0.1, 1e-5) } else { (1e-4, 1e-4, 1e-5) };
        self.p = zeros::<N>();
        for i in 0..3 {
            self.p[ROT + i][ROT + i] = p_rot;
            self.p[POS + i][POS + i] = 1e-6;
            self.p[VEL + i][VEL + i] = p_vel;
            self.p[BG + i][BG + i] = p_bg;
            self.p[BA + i][BA + i] = 1e-2;
        }
        self.time = last.time;
        let mut sorted = std::mem::take(&mut self.init_imu);
        sorted.sort_by(|a, b| a.time.total_cmp(&b.time));
        for s in sorted {
            if s.time <= self.time {
                self.last_imu = Some(s);
            } else {
                self.imu.push_back(s);
            }
        }

        // The sensor was still: no deskewing for the first frame. If it was already
        // moving, seed the map from the last two turns of the head only, deskewed with the
        // gyro and the speed that lines the two turns up; the rest is dropped.
        let mut frame = std::mem::take(&mut self.pending);
        let r = DMat3::from_quat(self.x.rot);
        let body: Vec<Vec3> = if moving {
            frame.retain(|tp| tp.time >= last.time - 2.0 * HEAD_TURN);
            self.settle_until = last.time + SETTLE_TIME;
            let (body, velocity) = self.align_two_turns(&frame, &window, last.time);
            self.x.vel = r * velocity;
            body
        } else {
            frame.iter().map(|tp| (tp.point.position().as_dvec3() + self.lidar_in_imu).as_vec3()).collect()
        };
        self.integrate(&frame, &body, r, self.x.pos, true, true);
        self.status.phase = HandheldPhase::Tracking;
        self.status.imu_in_sync = true;
        true
    }

    /// For a start on the move: finds the velocity (IMU frame at `end`) that lines up the last
    /// two turns of the head, with the gyro supplying the rotation. Returns the points
    /// deskewed into the IMU frame at `end`, and that velocity.
    fn align_two_turns(&self, frame: &[TimedPoint], imu: &[ImuSample], end: f64) -> (Vec<Vec3>, DVec3) {
        let mut gyro = GyroIntegrator::default();
        for s in imu {
            gyro.add(s);
        }
        let rotated: Vec<Vec3> = frame
            .iter()
            .map(|tp| {
                let p = tp.point.position() + self.lidar_in_imu.as_vec3();
                gyro.relative_rotation(tp.time, end).map_or(p, |r| r * p)
            })
            .collect();
        let deskew = |v: DVec3| -> Vec<Vec3> {
            rotated.iter().zip(frame).map(|(p, tp)| *p + (v * (tp.time - end)).as_vec3()).collect()
        };
        let split = frame.partition_point(|tp| tp.time < end - HEAD_TURN);
        let max_d2 = (3.0 * self.tuning.map_resolution).powi(2);
        let mut velocity = DVec3::ZERO;
        for _ in 0..10 {
            let body = deskew(velocity);
            let mut first_turn = VoxelMap::new(self.tuning.map_resolution, 1);
            first_turn.add(voxel_centroids(&body[..split], self.tuning.map_resolution));
            let (mut a, mut b) = (DMat3::IDENTITY * 1e-3, DVec3::ZERO);
            for q in voxel_centroids(&body[split..], self.tuning.scan_voxel) {
                let mut nn = [Vec3::ZERO; K];
                if first_turn.knn::<K>(q, max_d2, &mut nn) < K || !spans_a_plane(&nn, MIN_PLANE_SPREAD) {
                    continue;
                }
                let Some((n, d)) = fit_plane(&nn, self.tuning.plane_threshold) else { continue };
                let res = n.dot(q.as_dvec3()) + d;
                a += DMat3::from_cols(n * n.x, n * n.y, n * n.z);
                b -= n * res;
            }
            // The two turns are one head turn apart, so a gap of d means a speed error of
            // d / HEAD_TURN.
            let step = a.inverse() * b / HEAD_TURN;
            velocity = (velocity + step).clamp_length_max(MAX_SPEED);
            if step.length() < 1e-3 {
                break;
            }
        }
        (deskew(velocity), velocity)
    }

    fn next_frame_end(&self) -> Option<f64> {
        if self.status.phase != HandheldPhase::Tracking {
            return None;
        }
        let latest = self.pending.last()?.time;
        let candidate = self.time + self.config.frame_duration;
        if latest <= candidate {
            return None;
        }
        // Wait for the IMU to cover the frame (it arrives interleaved with the points).
        if let Some(imu_latest) = self.imu.back().map(|s| s.time) {
            if imu_latest < candidate && latest - candidate < 0.3 {
                return None;
            }
        }
        // Always regular frames, also when catching up: a frame takes a fraction of its own
        // duration to process, and longer frames lean harder on the gyro, which can be far off.
        Some(candidate)
    }

    /// One IMU integration step over `dt` with measurement (gyro, accel).
    fn propagate(&mut self, gyro: DVec3, accel: DVec3, dt: f64) -> Step {
        let x = self.x;
        let omega = gyro - x.bg;
        let a = accel * self.accel_scale - x.ba;
        let r = DMat3::from_quat(x.rot);
        let acc = r * a + self.gravity;
        let step = Step { t: self.time, rot: x.rot, pos: x.pos, vel: x.vel, omega, acc };
        if dt <= 0.0 {
            return step;
        }
        self.x.rot = (x.rot * DQuat::from_scaled_axis(omega * dt)).normalize();
        self.x.pos = x.pos + x.vel * dt + 0.5 * acc * dt * dt;
        self.x.vel = x.vel + acc * dt;
        self.time += dt;

        // Error-state transition (right-perturbed orientation).
        let mut f = identity::<N>();
        set_block(&mut f, ROT, ROT, DMat3::from_quat(DQuat::from_scaled_axis(-omega * dt)));
        set_block(&mut f, ROT, BG, DMat3::IDENTITY * -dt);
        set_block(&mut f, POS, VEL, DMat3::IDENTITY * dt);
        set_block(&mut f, VEL, ROT, r * skew(a) * -dt);
        set_block(&mut f, VEL, BA, r * -dt);
        let fp = mul(&f, &self.p);
        self.p = mul_t(&fp, &f);
        let t = &self.tuning;
        let dt2 = dt * dt;
        // While settling after a start on the move, the map is still too thin to correct the
        // gyro from; over so short a time the gyro is the better guide.
        let gyro_bias_cov = if self.time < self.settle_until { SETTLING_GYRO_BIAS_COV } else { t.gyro_bias_cov };
        for i in 0..3 {
            self.p[ROT + i][ROT + i] += t.gyro_cov * dt2;
            self.p[VEL + i][VEL + i] += t.accel_cov * dt2;
            self.p[BG + i][BG + i] += gyro_bias_cov * dt2;
            self.p[BA + i][BA + i] += t.accel_bias_cov * dt2;
        }
        step
    }

    /// Propagates to `t_end`, returning the intermediate steps for deskewing.
    fn propagate_to(&mut self, t_end: f64) -> Vec<Step> {
        let mut steps = Vec::with_capacity(32);
        let fallback = ImuSample {
            time: self.time,
            gyro: self.x.bg.as_vec3(),
            accel: ((-(self.x.rot.inverse() * self.gravity) + self.x.ba) / self.accel_scale).as_vec3(),
        };
        let mut prev = self.last_imu.unwrap_or(fallback);
        while let Some(&s) = self.imu.front() {
            if s.time > t_end {
                break;
            }
            self.imu.pop_front();
            if s.time <= self.time {
                prev = s;
                continue;
            }
            // Mid-point of the two samples bounding the interval.
            let gyro = 0.5 * (prev.gyro + s.gyro).as_dvec3();
            let dt = s.time - self.time;
            let accel = if dt > MAX_IMU_GAP { self.accel_at_rest() } else { 0.5 * (prev.accel + s.accel).as_dvec3() };
            steps.push(self.propagate(gyro, accel, dt));
            prev = s;
        }
        if t_end > self.time {
            // Past the last IMU sample: hold its reading briefly, but don't extrapolate one
            // (vibration-noisy) sample across a long gap.
            let dt = t_end - self.time;
            let accel = if dt > MAX_IMU_GAP { self.accel_at_rest() } else { prev.accel.as_dvec3() };
            steps.push(self.propagate(prev.gyro.as_dvec3(), accel, dt));
        }
        self.last_imu = Some(prev);
        steps
    }

    /// The accelerometer reading that means "no acceleration" in the current attitude.
    fn accel_at_rest(&self) -> DVec3 {
        (-(self.x.rot.inverse() * self.gravity) + self.x.ba) / self.accel_scale
    }

    /// Tracking failed for this frame: go back to the last good position, at rest, with the
    /// position uncertain enough for the next frames to lock on again (keeping the
    /// gyro-propagated attitude, which doesn't depend on the failed match).
    fn lose_track(&mut self, predicted: State) {
        self.lost_frames += 1;
        self.status.frames_degraded += 1;
        let good = self.last_good;
        self.x = State { rot: predicted.rot, pos: good.pos, vel: DVec3::ZERO, bg: good.bg, ba: good.ba };
        for i in 0..N {
            for j in 0..N {
                let pos_or_vel = |k: usize| (POS..VEL + 3).contains(&k);
                if (pos_or_vel(i) || pos_or_vel(j)) && i != j {
                    self.p[i][j] = 0.0;
                }
            }
        }
        for i in 0..3 {
            self.p[POS + i][POS + i] = 0.05;
            self.p[VEL + i][VEL + i] = 0.25;
        }
    }

    fn process_frame(&mut self, frame_end: f64) {
        let split = self.pending.iter().position(|p| p.time > frame_end).unwrap_or(self.pending.len());
        let cutoff = self.time - 0.05;
        let frame: Vec<TimedPoint> = self.pending.drain(..split).filter(|p| p.time > cutoff).collect();
        let imu_latest = self.imu.back().map(|s| s.time);
        self.status.imu_in_sync = imu_latest.is_some_and(|t| t >= frame_end - 0.5);

        // 1. Propagate.
        let steps = self.propagate_to(frame_end);
        if frame.is_empty() || steps.is_empty() {
            return;
        }

        // 2. Deskew into the IMU frame at the end of the frame.
        let (end_rot, end_pos) = (self.x.rot, self.x.pos);
        let end_inv = end_rot.inverse();
        let body: Vec<Vec3> = frame
            .iter()
            .map(|tp| {
                if !self.config.deskew {
                    return (end_inv * (end_rot * (tp.point.position().as_dvec3() + self.lidar_in_imu))).as_vec3();
                }
                let i = steps.partition_point(|s| s.t <= tp.time).saturating_sub(1);
                let (r, p) = steps[i].at(tp.time);
                let pi = tp.point.position().as_dvec3() + self.lidar_in_imu;
                (end_inv * (r * pi + p - end_pos)).as_vec3()
            })
            .collect();

        // 3. Iterated update, then a sanity check: enough matches (more while re-acquiring
        // after losing track) and a speed a person could carry the lidar at.
        let predicted = self.x;
        let source = voxel_centroids(&body, self.tuning.scan_voxel);
        let matched = self.update(&source);
        // Lost, or no lidar for a while (IMU-only drift): demand a clearly good match.
        let reacquiring = self.lost_frames > 0 || frame_end - self.last_good_time > 1.0;
        let needed = if reacquiring { (source.len() / 4).max(30) } else { 0 };
        let ok = matched && self.status.last_correspondences >= needed && self.x.vel.length() < MAX_SPEED;
        if ok {
            self.lost_frames = 0;
            self.last_good = self.x;
            self.last_good_time = frame_end;
        } else {
            self.lose_track(predicted);
        }
        self.status.lost = self.lost_frames > 0;

        // 4. Output and map: only frames that registered (a lost frame's points would be
        // in the wrong place).
        let r = DMat3::from_quat(self.x.rot);
        let pos = self.x.pos;
        self.integrate(&frame, &body, r, pos, ok, ok);
        self.status.frames_processed += 1;
        self.status.gyro_bias = self.x.bg.as_vec3();
        if self.map.voxel_count() > 3_000_000 {
            self.map.remove_far(self.last_position, self.config.max_range * 1.5);
        }
    }

    /// Iterated error-state Kalman update. Returns false if there were too few matches.
    fn update(&mut self, source: &[Vec3]) -> bool {
        let Some(p_inv) = spd_inverse(&self.p) else {
            return false;
        };
        let prior = self.x;
        let sigma2 = self.tuning.lidar_sigma * self.tuning.lidar_sigma;
        let plane_threshold = self.tuning.plane_threshold;
        let max_d2 = (3.0 * self.tuning.map_resolution).powi(2);
        let mut posterior = None;
        let mut iterations = 0;
        let mut last = Accum::default();
        for _ in 0..self.tuning.max_iterations {
            iterations += 1;
            let r = DMat3::from_quat(self.x.rot);
            let rt = r.transpose();
            let t = self.x.pos;
            let map = &self.map;
            let acc = source
                .par_iter()
                .fold(Accum::default, |mut acc, &q| {
                    let qd = q.as_dvec3();
                    let w = r * qd + t;
                    let mut nn = [Vec3::ZERO; K];
                    if map.knn::<K>(w.as_vec3(), max_d2, &mut nn) < K {
                        return acc;
                    }
                    let Some((n, d)) = fit_plane(&nn, plane_threshold) else { return acc };
                    let res = n.dot(w) + d;
                    // Reject matches that are far off relative to the range (FAST-LIO rule).
                    if qd.length() <= 81.0 * res * res {
                        return acc;
                    }
                    let jr = qd.cross(rt * n);
                    let h = [jr.x, jr.y, jr.z, n.x, n.y, n.z];
                    for i in 0..6 {
                        for j in 0..6 {
                            acc.hth[i][j] += h[i] * h[j];
                        }
                        acc.htr[i] += h[i] * res;
                    }
                    acc.count += 1;
                    acc.sse += res * res;
                    acc
                })
                .reduce(Accum::default, Accum::merge);
            last = acc.clone();
            if acc.count < 30.max(source.len() / 20) {
                break;
            }

            // Normal equations of the MAP problem around the current estimate:
            // (HᵀH/σ² + P⁻¹) dx = −(Hᵀr/σ² + P⁻¹ (x ⊟ prior))
            let mut m = p_inv;
            let mut b = [0.0; N];
            for i in 0..6 {
                for j in 0..6 {
                    m[i][j] += acc.hth[i][j] / sigma2;
                }
                b[i] -= acc.htr[i] / sigma2;
            }
            let delta = self.boxminus(&prior);
            let pd = mat_vec(&p_inv, &delta);
            for i in 0..N {
                b[i] -= pd[i];
            }
            let Some(m_inv) = spd_inverse(&m) else { break };
            let dx = mat_vec(&m_inv, &b);
            self.boxplus(&dx);
            posterior = Some(m_inv);
            let dtheta = (dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]).sqrt();
            let dpos = (dx[3] * dx[3] + dx[4] * dx[4] + dx[5] * dx[5]).sqrt();
            if dtheta < 1e-5 && dpos < 1e-4 {
                break;
            }
        }
        self.status.last_correspondences = last.count;
        self.status.last_iterations = iterations;
        self.status.last_rmse = if last.count > 0 { (last.sse / last.count as f64).sqrt() as f32 } else { 0.0 };
        match posterior {
            Some(mut p) => {
                symmetrize(&mut p);
                self.p = p;
                true
            }
            None => {
                self.x = prior;
                false
            }
        }
    }

    fn boxminus(&self, prior: &State) -> [f64; N] {
        let mut d = [0.0; N];
        let r = log_rot(prior.rot.inverse() * self.x.rot);
        let parts = [r, self.x.pos - prior.pos, self.x.vel - prior.vel, self.x.bg - prior.bg, self.x.ba - prior.ba];
        for (k, v) in parts.iter().enumerate() {
            d[3 * k] = v.x;
            d[3 * k + 1] = v.y;
            d[3 * k + 2] = v.z;
        }
        d
    }

    fn boxplus(&mut self, dx: &[f64; N]) {
        let v = |i: usize| DVec3::new(dx[i], dx[i + 1], dx[i + 2]);
        self.x.rot = (self.x.rot * DQuat::from_scaled_axis(v(ROT))).normalize();
        self.x.pos += v(POS);
        self.x.vel += v(VEL);
        self.x.bg += v(BG);
        self.x.ba += v(BA);
    }

    fn integrate(
        &mut self,
        frame: &[TimedPoint],
        body: &[Vec3],
        r: DMat3,
        pos: DVec3,
        add_to_map: bool,
        add_to_output: bool,
    ) {
        let rf = r.as_mat3();
        let tf = pos.as_vec3();
        // While the filter settles after starting on the move, its early frames are
        // smeared; keep them out of the output.
        let room = if !add_to_output || self.time < self.settle_until {
            0
        } else {
            self.config.max_output_points.saturating_sub(self.output.len())
        };
        self.output.reserve(room.min(body.len()));
        let frame_index = self.trajectory.len() as u32;
        let mut world = Vec::with_capacity(body.len());
        for (i, (src, &b)) in frame.iter().zip(body).enumerate() {
            let w = rf * b + tf;
            world.push(w);
            if i < room {
                self.output.push(LidarPoint::new(w.x, w.y, w.z, src.point.intensity));
                self.output_frames.push(frame_index);
            }
        }
        if add_to_map {
            self.map.add(voxel_centroids(&world, self.tuning.map_resolution));
        }
        // Report the lidar pose (lidar axes coincide with the IMU's).
        let lidar_pos = (pos + r * self.lidar_in_imu).as_vec3();
        let pose = Pose::new(Quat::from_mat3(&rf).normalize(), lidar_pos);
        if !self.poses.is_empty() {
            self.status.distance_travelled += (lidar_pos - self.last_position).length();
        }
        self.last_position = lidar_pos;
        self.poses.push((self.time, pose));
        self.trajectory.push(lidar_pos);
        self.status.pose = pose;
        self.status.map_voxels = self.map.voxel_count();
        self.status.output_points = self.output.len();
    }
}

/// Whether `pts` spread at least `min_spread` (m, RMS) in two directions. Points along one line
/// don't fix a plane's normal.
fn spans_a_plane(pts: &[Vec3; K], min_spread: f64) -> bool {
    let c = pts.iter().fold(DVec3::ZERO, |s, p| s + p.as_dvec3()) / K as f64;
    let mut cov = [[0.0f64; 3]; 3];
    for p in pts {
        let a = (p.as_dvec3() - c).to_array();
        for i in 0..3 {
            for j in 0..3 {
                cov[i][j] += a[i] * a[j] / K as f64;
            }
        }
    }
    sym_eigen3(cov).0[1] > min_spread * min_spread
}

/// Plane through `pts` as (unit normal, offset) with n·x + d = 0, if they are flat enough.
fn fit_plane(pts: &[Vec3; K], threshold: f32) -> Option<(DVec3, f64)> {
    let c = pts.iter().fold(DVec3::ZERO, |s, p| s + p.as_dvec3()) / K as f64;
    let mut cov = [[0.0f64; 3]; 3];
    for p in pts {
        let d = p.as_dvec3() - c;
        let a = [d.x, d.y, d.z];
        for i in 0..3 {
            for j in 0..3 {
                cov[i][j] += a[i] * a[j];
            }
        }
    }
    let (_, vecs) = sym_eigen3(cov);
    let n = DVec3::from_array(vecs[0]).normalize();
    let d = -n.dot(c);
    let thr = threshold as f64;
    if pts.iter().any(|p| (n.dot(p.as_dvec3()) + d).abs() > thr) {
        return None;
    }
    Some((n, d))
}
