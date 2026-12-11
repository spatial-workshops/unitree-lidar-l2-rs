//! End-to-end test of the handheld pipeline on simulated data: a room with a few boxes,
//! scanned by a sensor that is held still for a moment and then waved around.

use glam::{Quat, Vec3};
use lidar_kit::demo::SplitMix64;
use lidar_kit::odometry::*;
use lidar_kit::LidarPoint;
use std::time::Instant;

#[test]
fn tracks_simulated_handheld_motion() {
    let sim = HandheldSimulator::new();
    let data = sim.generate(6.0, 64_000.0);

    let start = Instant::now();
    let mut odometry = HandheldOdometry::new(HandheldConfig { lidar_inertial: true, ..Default::default() });
    feed(&mut odometry, &data);
    odometry.flush();
    let elapsed = start.elapsed().as_secs_f64();

    let status = odometry.status().clone();
    assert_eq!(status.phase, HandheldPhase::Tracking);
    assert!(status.frames_processed > 40, "frames {}", status.frames_processed);

    // Gyro bias must be recovered from the hold-still phase.
    assert!((status.gyro_bias - sim.gyro_bias).length() < 0.003, "bias {:?}", status.gyro_bias);

    let (pos_err, rot_err) = trajectory_error(&odometry, &sim);
    let map_err = median_scene_distance(odometry.output(), &sim);
    report("handheld (IMU+deskew)", elapsed, &status, pos_err, rot_err, map_err);

    assert!(pos_err < 0.05, "max position error {pos_err} m");
    assert!(rot_err < 1.0, "max rotation error {rot_err}°");
    assert!(map_err < 0.02, "median distance of output points to true surfaces {map_err} m");
    assert!(status.frames_degraded < 3, "degraded {}", status.frames_degraded);
}

#[test]
fn deskew_improves_map_sharpness() {
    let sim = HandheldSimulator::new();
    let data = sim.generate(4.0, 30_000.0);

    let mut naive = HandheldOdometry::new(HandheldConfig { deskew: false, lidar_inertial: true, ..Default::default() });
    feed(&mut naive, &data);
    naive.flush();

    let mut full = HandheldOdometry::new(HandheldConfig { lidar_inertial: true, ..Default::default() });
    feed(&mut full, &data);
    full.flush();

    let naive_err = median_scene_distance(naive.output(), &sim);
    let full_err = median_scene_distance(full.output(), &sim);
    let (p, r) = trajectory_error(&naive, &sim);
    report("no deskew", 0.0, naive.status(), p, r, naive_err);
    assert!(full_err < naive_err, "deskewed {full_err} vs naive {naive_err}");
}

#[test]
fn gyro_integrator_recovers_rotation() {
    let mut g = GyroIntegrator::default();
    // 1 rad/s about Z for 1 s at 200 Hz.
    for i in 0..=200 {
        g.add(&ImuSample { time: i as f64 / 200.0, gyro: Vec3::Z, accel: Vec3::new(0.0, 0.0, 9.81) });
    }
    let r = g.relative_rotation(1.0, 0.0).unwrap();
    assert!((quat_angle(r) - 1.0).abs() < 1e-3);
    let (axis, _) = r.to_axis_angle();
    assert!((axis.z - 1.0).abs() < 1e-3);
    // Mid-point interpolation.
    assert!((quat_angle(g.relative_rotation(0.5025, 0.0).unwrap()) - 0.5025).abs() < 1e-3);
}

#[test]
fn icp_recovers_known_offset() {
    // Three orthogonal planes, sampled on a grid.
    let mut pts = Vec::new();
    for i in 0..40 {
        for j in 0..40 {
            let (a, b) = (i as f32 * 0.1, j as f32 * 0.1);
            pts.push(Vec3::new(a, b, 0.0));
            pts.push(Vec3::new(a, 0.0, b));
            pts.push(Vec3::new(0.0, a, b));
        }
    }
    let mut map = VoxelMap::new(0.3, 20);
    map.add(pts.iter().copied());
    let truth = Pose::new(quat_exp(Vec3::new(0.02, -0.03, 0.05)), Vec3::new(0.1, -0.05, 0.08));
    let inv = truth.inverse();
    let source: Vec<Vec3> = voxel_downsample(&pts, 0.15).into_iter().map(|p| inv.apply(p)).collect();
    let result = register(&source, &map, Pose::IDENTITY, 1.0, 0.1, 30, 1e-4);
    assert!((result.pose.translation - truth.translation).length() < 0.005);
    assert!(quat_angle(result.pose.rotation.inverse() * truth.rotation) < 0.002);
}

#[test]
fn solve6_solves_identity_system() {
    let mut h = [0.0; 36];
    for i in 0..6 {
        h[i * 7] = 2.0;
    }
    let x = solve6(&h, &[2.0, 4.0, 6.0, 8.0, 10.0, 12.0]).unwrap();
    for (i, v) in x.iter().enumerate() {
        assert!((v - (i + 1) as f64).abs() < 1e-6);
    }
}

// --- Helpers ---

fn feed(odometry: &mut HandheldOdometry, data: &SimOutput) {
    // Interleave like the real stream: ~1 packet of 300 points, IMU as time passes.
    let mut imu_index = 0;
    for (k, chunk) in data.points.chunks(300).enumerate() {
        let t = chunk.last().unwrap().time;
        while imu_index < data.imu.len() && data.imu[imu_index].time <= t {
            odometry.add_imu(&data.imu[imu_index]);
            imu_index += 1;
        }
        odometry.add_points(chunk);
        if k % 10 == 0 {
            odometry.process();
        }
    }
    for s in &data.imu[imu_index..] {
        odometry.add_imu(s);
    }
}

/// Max errors over all frames: estimated pose vs ground truth (both start at origin).
fn trajectory_error(o: &HandheldOdometry, sim: &HandheldSimulator) -> (f32, f32) {
    // The estimate's world frame is gravity-aligned at the start pose; the simulator's initial
    // attitude is a pure pitch, so after levelling both frames coincide.
    let (mut max_pos, mut max_rot) = (0.0f32, 0.0f32);
    for &(t, pose) in o.poses() {
        let truth = sim.pose(t);
        max_pos = max_pos.max((pose.translation - truth.translation).length());
        max_rot = max_rot.max(quat_angle(pose.rotation.inverse() * truth.rotation).to_degrees());
    }
    (max_pos, max_rot)
}

fn median_scene_distance(points: &[LidarPoint], sim: &HandheldSimulator) -> f32 {
    if points.is_empty() {
        return f32::INFINITY;
    }
    let step = (points.len() / 20_000).max(1);
    let mut d: Vec<f32> = points.iter().step_by(step).map(|p| sim.scene.distance(p.position())).collect();
    d.sort_by(f32::total_cmp);
    d[d.len() / 2]
}

fn report(name: &str, elapsed: f64, s: &HandheldStatus, pos_err: f32, rot_err: f32, map_err: f32) {
    let frames = s.frames_processed;
    let msg = format!(
        "{name}: {frames} frames ({} degraded), {:.1} ms/frame, max pos err {pos_err:.3} m, max rot err {rot_err:.2}°, median map err {map_err:.4} m",
        s.frames_degraded,
        if frames > 0 { elapsed * 1000.0 / frames as f64 } else { 0.0 }
    );
    println!("{msg}");
    // Surfaces as an annotation on GitHub Actions.
    if std::env::var_os("GITHUB_ACTIONS").is_some() {
        println!("::notice title=Odometry::{msg}");
    }
}

// --- Simulator ---

#[derive(Clone, Copy)]
struct Aabb {
    lo: Vec3,
    hi: Vec3,
}

impl Aabb {
    const fn new(lo: [f32; 3], hi: [f32; 3]) -> Self {
        Self { lo: Vec3::from_array(lo), hi: Vec3::from_array(hi) }
    }

    /// Ray/box hit distance from outside (slab method).
    fn hit(&self, o: Vec3, d: Vec3) -> Option<f32> {
        let inv = d.recip();
        let (t1, t2) = ((self.lo - o) * inv, (self.hi - o) * inv);
        let tmin = t1.min(t2).max_element();
        let tmax = t1.max(t2).min_element();
        if tmax < tmin.max(0.0) {
            return None;
        }
        (tmin > 0.0).then_some(tmin)
    }

    fn distance(&self, p: Vec3) -> f32 {
        let c = (self.lo + self.hi) / 2.0;
        let h = (self.hi - self.lo) / 2.0;
        let q = (p - c).abs() - h;
        let outside = q.max(Vec3::ZERO).length();
        let inside = q.max_element().min(0.0);
        (outside + inside).abs()
    }
}

struct Scene {
    room: Aabb,
    boxes: [Aabb; 4],
}

impl Scene {
    fn new() -> Self {
        Self {
            room: Aabb::new([-4.0, -3.0, -1.2], [6.0, 4.0, 2.0]),
            boxes: [
                Aabb::new([2.0, 1.0, -1.2], [2.6, 1.6, 2.0]),      // pillar
                Aabb::new([-2.5, -2.0, -1.2], [-1.5, -0.8, -0.4]), // low cabinet
                Aabb::new([3.5, -2.5, -1.2], [5.0, -1.5, 0.5]),    // shelf
                Aabb::new([-1.0, 2.8, 0.2], [0.5, 4.0, 1.0]),      // wall unit
            ],
        }
    }

    fn cast(&self, o: Vec3, d: Vec3) -> Option<f32> {
        // Inside the room: exit distance.
        let inv = d.recip();
        let (t1, t2) = ((self.room.lo - o) * inv, (self.room.hi - o) * inv);
        let mut best = t1.max(t2).min_element();
        for b in &self.boxes {
            if let Some(t) = b.hit(o, d) {
                if t < best {
                    best = t;
                }
            }
        }
        (best.is_finite() && best > 0.0).then_some(best)
    }

    fn distance(&self, p: Vec3) -> f32 {
        let q = p - self.room.lo;
        let r = self.room.hi - p;
        let mut d = q.min_element().min(r.min_element()).abs();
        for b in &self.boxes {
            d = d.min(b.distance(p));
        }
        d
    }
}

struct SimOutput {
    points: Vec<TimedPoint>,
    imu: Vec<ImuSample>,
}

struct HandheldSimulator {
    scene: Scene,
    still_time: f64,
    gyro_bias: Vec3,
    initial_tilt: Quat,
    t0: f64,
}

impl HandheldSimulator {
    fn new() -> Self {
        Self {
            scene: Scene::new(),
            still_time: 1.3,
            gyro_bias: Vec3::new(0.010, -0.020, 0.006),
            initial_tilt: Quat::from_axis_angle(Vec3::Y, 0.12), // pure pitch
            t0: 1_000.0,                                        // lidar clock offset
        }
    }

    /// Ground-truth sensor pose (body -> world) at lidar time `t`.
    fn pose(&self, t: f64) -> Pose {
        let tau = (t - self.t0 - self.still_time).max(0.0) as f32;
        // Smooth ramp-in so velocity starts at zero.
        let ramp = if tau < 1.0 { tau * tau * (3.0 - 2.0 * tau) } else { 1.0 };
        let p = Vec3::new(0.9 * (0.5 * tau).sin(), 0.6 * (1.0 - (0.45 * tau).cos()), 0.12 * (1.1 * tau).sin()) * ramp;
        let yaw = 0.7 * (0.8 * tau).sin() * ramp;
        let pitch = 0.18 * (1.3 * tau).sin() * ramp;
        let roll = 0.15 * (1.7 * tau).sin() * ramp;
        let q = Quat::from_axis_angle(Vec3::Z, yaw)
            * Quat::from_axis_angle(Vec3::Y, pitch)
            * Quat::from_axis_angle(Vec3::X, roll);
        Pose::new((q * self.initial_tilt).normalize(), p)
    }

    fn generate(&self, duration: f64, points_per_second: f64) -> SimOutput {
        let mut rng = SplitMix64::new(7);
        let n = (duration * points_per_second) as usize;
        let mut points = Vec::with_capacity(n);
        let golden = std::f32::consts::PI * (3.0 - 5f32.sqrt());
        for i in 0..n {
            let t = self.t0 + i as f64 / points_per_second;
            // Spiral-ish coverage of most of the sphere (the L2 sees 360° x 96°+).
            let z = rng.next_unit() as f32 * 1.6 - 0.6;
            let r = (1.0 - z * z).sqrt();
            let phi = i as f32 * golden + rng.next_unit() as f32 * 0.01;
            let dir_body = Vec3::new(r * phi.cos(), r * phi.sin(), z);
            let pose = self.pose(t);
            let dir_world = pose.rotation * dir_body;
            let Some(range) = self.scene.cast(pose.translation, dir_world) else { continue };
            let noisy = range + (rng.next_unit() - 0.5) as f32 * 0.01;
            let p = dir_body * noisy;
            points.push(TimedPoint { point: LidarPoint::new(p.x, p.y, p.z, 100.0), time: t });
        }

        let mut imu = Vec::new();
        let rate = 250.0;
        let h = 1e-3;
        for k in 0..(duration * rate) as usize {
            let t = self.t0 + k as f64 / rate;
            let (qa, qb) = (self.pose(t - h).rotation, self.pose(t + h).rotation);
            let dq = (qa.inverse() * qb).normalize();
            let angle = quat_angle(dq);
            let axis = if angle > 1e-9 {
                let (axis, _) = dq.to_axis_angle();
                axis * if dq.w < 0.0 { -1.0 } else { 1.0 }
            } else {
                Vec3::Z
            };
            let omega = axis * angle / (2.0 * h) as f32;
            // Specific force = R^T (a + g); acceleration by finite differences.
            let p0 = self.pose(t - 0.01).translation;
            let p1 = self.pose(t).translation;
            let p2 = self.pose(t + 0.01).translation;
            let a = (p2 - 2.0 * p1 + p0) / (0.01f32 * 0.01);
            let f = self.pose(t).rotation.inverse() * (a + Vec3::new(0.0, 0.0, 9.81));
            imu.push(ImuSample { time: t, gyro: omega + self.gyro_bias, accel: f });
        }
        SimOutput { points, imu }
    }
}
