//! Lidar-inertial odometry for handheld scanning.
//!
//! Pipeline, per ~0.1 s frame of points:
//! 1. **Initialise** (sensor held still for `init_duration`): estimate the gyro bias and the
//!    gravity direction from the IMU, so the map comes out level (+Z up).
//! 2. **Predict** the new pose: rotation from the integrated gyro, translation from a
//!    constant-velocity model.
//! 3. **Deskew**: the lidar keeps moving while a frame is collected, so every point is moved
//!    into the sensor frame at the end of the frame using the gyro rotation at its own
//!    timestamp (plus the predicted velocity).
//! 4. **Register** the deskewed frame against the local voxel map with robust ICP to fix the
//!    remaining drift (the IMU alone cannot give position).
//! 5. **Integrate** the frame into the map and the output cloud.
//!
//! Not thread-safe: feed and process it from one thread (see [`super::HandheldMapper`]).

use super::gyro::GyroIntegrator;
use super::icp;
use super::pose::{quat_angle, rotation_between, ImuSample, Pose, TimedPoint};
use super::voxel_map::{voxel_downsample, VoxelMap};
use crate::cloud::LidarPoint;
use glam::{Mat3, Quat, Vec3};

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
    /// Use the gyro for prediction and deskewing (turn off to compare).
    pub use_imu: bool,
    /// Deskew points within each frame.
    pub deskew: bool,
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
            deskew: true,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HandheldPhase {
    #[default]
    Initializing,
    Tracking,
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

pub struct HandheldOdometry {
    config: HandheldConfig,
    status: HandheldStatus,
    /// Registered, deskewed points in the world frame (gravity aligned, origin = start pose).
    output: Vec<LidarPoint>,
    /// Sensor positions, one per frame.
    trajectory: Vec<Vec3>,
    poses: Vec<(f64, Pose)>,

    pending: Vec<TimedPoint>,
    init_imu: Vec<ImuSample>,
    gyro: GyroIntegrator,
    map: VoxelMap,
    last_frame_end: f64,
    velocity: Vec3,
    sigma: f32,
    sigma_samples: usize,
}

impl HandheldOdometry {
    pub fn new(config: HandheldConfig) -> Self {
        let map = VoxelMap::new(config.map_voxel_size, config.max_points_per_voxel);
        let sigma = config.initial_threshold / 3.0;
        Self {
            config,
            status: HandheldStatus::default(),
            output: Vec::new(),
            trajectory: Vec::new(),
            poses: Vec::new(),
            pending: Vec::new(),
            init_imu: Vec::new(),
            gyro: GyroIntegrator::default(),
            map,
            last_frame_end: 0.0,
            velocity: Vec3::ZERO,
            sigma,
            sigma_samples: 0,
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

    /// Hands over the output cloud and trajectory.
    pub fn into_parts(self) -> (Vec<LidarPoint>, Vec<Vec3>, HandheldStatus) {
        (self.output, self.trajectory, self.status)
    }

    // --- Input ---

    pub fn add_points(&mut self, points: &[TimedPoint]) {
        let lo = self.config.min_range * self.config.min_range;
        let hi = self.config.max_range * self.config.max_range;
        self.pending.extend(points.iter().filter(|tp| {
            let p = tp.point;
            let d2 = p.x * p.x + p.y * p.y + p.z * p.z;
            d2 >= lo && d2 <= hi
        }));
    }

    pub fn add_imu(&mut self, imu: &ImuSample) {
        self.status.imu_samples += 1;
        if self.status.phase == HandheldPhase::Initializing {
            self.init_imu.push(*imu);
        } else {
            self.gyro.add(imu);
        }
    }

    // --- Processing ---

    /// Processes every complete frame available. Returns the number of frames processed.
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

    /// Processes whatever is left (end of scan).
    pub fn flush(&mut self) {
        self.process();
        if self.status.phase == HandheldPhase::Tracking {
            if let Some(last) = self.pending.last() {
                if last.time > self.last_frame_end {
                    let t = last.time;
                    self.process_frame(t);
                }
            }
        }
    }

    // --- Initialisation ---

    fn initialize(&mut self) -> bool {
        self.pending.sort_by(|a, b| a.time.total_cmp(&b.time));
        let (Some(first), Some(last)) = (self.pending.first().copied(), self.pending.last().copied()) else {
            return false;
        };
        if last.time - first.time < self.config.init_duration {
            return false;
        }

        let mut gravity_body = Vec3::Z;
        if self.config.use_imu && !self.init_imu.is_empty() {
            // Only samples inside the hold-still window (if the clocks agree).
            let window: Vec<ImuSample> =
                self.init_imu.iter().filter(|s| s.time >= first.time - 0.1 && s.time <= last.time).copied().collect();
            let still: &[ImuSample] = if window.len() >= 10 { &window } else { &self.init_imu };
            let (mut g_sum, mut a_sum) = (Vec3::ZERO, Vec3::ZERO);
            for s in still {
                g_sum += s.gyro;
                a_sum += s.accel;
            }
            let n = still.len() as f32;
            self.gyro.bias = g_sum / n;
            if a_sum.length() > 0.0 {
                gravity_body = (a_sum / n).normalize();
            }
            let mut sorted = std::mem::take(&mut self.init_imu);
            sorted.sort_by(|a, b| a.time.total_cmp(&b.time));
            for s in &sorted {
                self.gyro.add(s);
            }
            self.status.gyro_bias = self.gyro.bias;
        }
        self.init_imu.clear();

        // Rotate the body so measured "up" (specific force) becomes world +Z.
        let start = Pose::new(rotation_between(gravity_body, Vec3::Z), Vec3::ZERO);
        let frame = std::mem::take(&mut self.pending);
        self.last_frame_end = last.time;
        // The sensor was still, so no deskewing is needed for the first frame.
        let pts: Vec<(LidarPoint, Vec3)> = frame.iter().map(|tp| (tp.point, tp.point.position())).collect();
        self.integrate(&pts, start, last.time, true);
        self.status.phase = HandheldPhase::Tracking;
        self.check_imu_sync(last.time);
        true
    }

    fn check_imu_sync(&mut self, t: f64) {
        match (self.config.use_imu, self.gyro.earliest_time(), self.gyro.latest_time()) {
            (true, Some(lo), Some(hi)) => self.status.imu_in_sync = t >= lo - 0.5 && t <= hi + 0.5,
            _ => self.status.imu_in_sync = false,
        }
    }

    // --- Tracking ---

    fn next_frame_end(&self) -> Option<f64> {
        if self.status.phase != HandheldPhase::Tracking {
            return None;
        }
        let latest = self.pending.last()?.time;
        let candidate = self.last_frame_end + self.config.frame_duration;
        if latest <= candidate {
            return None;
        }
        // Wait for the gyro to catch up (it arrives interleaved with point packets), unless
        // the IMU is missing or on another clock.
        if self.config.use_imu && self.status.imu_in_sync {
            if let Some(imu_latest) = self.gyro.latest_time() {
                if imu_latest < candidate && latest - candidate < 0.3 {
                    return None;
                }
            }
        }
        // If we fell behind, take a bigger bite (deskewing copes with longer frames).
        let backlog = latest - candidate;
        Some(if backlog > 0.5 { self.last_frame_end + backlog.min(0.3) } else { candidate })
    }

    fn process_frame(&mut self, frame_end: f64) {
        // Split off the frame's points (pending is in arrival order, which is time order).
        let split = self.pending.iter().position(|p| p.time > frame_end).unwrap_or(self.pending.len());
        let cutoff = self.last_frame_end - 0.05;
        let frame: Vec<TimedPoint> = self.pending.drain(..split).filter(|p| p.time > cutoff).collect();
        let frame_start = self.last_frame_end;
        let dt = (frame_end - frame_start) as f32;
        self.last_frame_end = frame_end;
        if frame.is_empty() {
            return;
        }

        self.check_imu_sync(frame_end);
        let use_gyro = self.config.use_imu && self.status.imu_in_sync;

        // 1. Predict.
        let previous = self.poses.last().expect("initialised").1;
        let delta_r = if let Some(r) = use_gyro.then(|| self.gyro.relative_rotation(frame_end, frame_start)).flatten() {
            r
        } else if self.poses.len() >= 2 {
            // Constant angular velocity from the last two poses.
            let (ta, a) = self.poses[self.poses.len() - 2];
            let (tb, b) = self.poses[self.poses.len() - 1];
            let rel = (a.rotation.inverse() * b.rotation).normalize();
            let ratio = ((frame_end - frame_start) / (tb - ta).max(1e-3)) as f32;
            Quat::IDENTITY.slerp(rel, ratio.min(3.0))
        } else {
            Quat::IDENTITY
        };
        let predicted = Pose::new((previous.rotation * delta_r).normalize(), previous.translation + self.velocity * dt);

        // 2. Deskew into the sensor frame at `frame_end`.
        let velocity_body = predicted.rotation.inverse() * self.velocity;
        let inverse_delta = delta_r.inverse();
        let mut deskewed: Vec<(LidarPoint, Vec3)> = Vec::with_capacity(frame.len());
        // Rotation lookups are cached per ~2 ms bucket; the gyro is far smoother than that.
        let mut cache_time = f64::NEG_INFINITY;
        let mut cache_rotation = Quat::IDENTITY;
        for tp in &frame {
            let p = tp.point.position();
            if !self.config.deskew {
                deskewed.push((tp.point, p));
                continue;
            }
            if (tp.time - cache_time).abs() > 0.002 {
                cache_time = tp.time;
                cache_rotation = match use_gyro.then(|| self.gyro.relative_rotation(tp.time, frame_end)).flatten() {
                    Some(r) => r,
                    None => {
                        let u = ((tp.time - frame_start) / (frame_end - frame_start).max(1e-6)) as f32;
                        inverse_delta.slerp(Quat::IDENTITY, u.clamp(0.0, 1.0))
                    }
                };
            }
            let back = (frame_end - tp.time) as f32;
            deskewed.push((tp.point, cache_rotation * p - velocity_body * back));
        }

        // 3. Register.
        let body: Vec<Vec3> = deskewed.iter().map(|d| d.1).collect();
        let source = voxel_downsample(&body, self.config.source_voxel_size);
        let threshold = (3.0 * self.sigma).clamp(0.1, 2.0);
        let result = icp::register(&source, &self.map, predicted, threshold, self.sigma / 3.0, 30, 1e-4);
        self.status.last_correspondences = result.correspondences;
        self.status.last_iterations = result.iterations;
        self.status.last_rmse = result.rmse;

        let ok = result.correspondences >= 30.max(source.len() / 10);
        let pose = if ok { result.pose } else { predicted };
        if !ok {
            self.status.frames_degraded += 1;
        }

        // 4. Adapt the correspondence threshold from how far the prediction was off.
        let correction = predicted.inverse() * pose;
        let model_error = correction.translation.length()
            + 2.0 * self.config.max_range * (quat_angle(correction.rotation) / 2.0).sin();
        if ok && ((pose.translation - previous.translation).length() > 0.02 || quat_angle(delta_r) > 0.005) {
            self.sigma_samples += 1;
            let e2 = model_error * model_error;
            let s2 = self.sigma * self.sigma + (e2 - self.sigma * self.sigma) / self.sigma_samples.min(50) as f32;
            self.sigma = s2.sqrt().max(0.05);
        }

        // 5. Velocity and map update.
        if dt > 0.0 {
            let new_velocity = (pose.translation - previous.translation) / dt;
            self.velocity = if ok { new_velocity } else { self.velocity * 0.5 };
        }
        self.status.distance_travelled += (pose.translation - previous.translation).length();
        self.integrate(&deskewed, pose, frame_end, ok);
        self.status.frames_processed += 1;

        if self.map.voxel_count() > 600_000 {
            self.map.remove_far(pose.translation, self.config.max_range * 1.5);
        }
    }

    fn integrate(&mut self, points: &[(LidarPoint, Vec3)], pose: Pose, time: f64, add_to_map: bool) {
        let r = Mat3::from_quat(pose.rotation);
        let t = pose.translation;
        let room = self.config.max_output_points.saturating_sub(self.output.len());
        self.output.reserve(room.min(points.len()));
        let mut world = Vec::with_capacity(points.len());
        for (i, (src, body)) in points.iter().enumerate() {
            let w = r * *body + t;
            world.push(w);
            if i < room {
                self.output.push(LidarPoint::new(w.x, w.y, w.z, src.intensity));
            }
        }
        if add_to_map {
            let thinned = voxel_downsample(&world, self.config.map_voxel_size * 0.5);
            self.map.add(thinned);
        }
        self.poses.push((time, pose));
        self.trajectory.push(t);
        self.status.pose = pose;
        self.status.map_voxels = self.map.voxel_count();
        self.status.output_points = self.output.len();
    }

    /// Registration-map points (downsampled), handy for a lightweight preview.
    pub fn map_points(&self) -> Vec<Vec3> {
        self.map.all_points()
    }
}
