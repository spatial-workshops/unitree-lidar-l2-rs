//! Handheld-scan accuracy benchmark on realistic simulated data.
//!
//! A sensor is walked twice around a furnished room (footstep bob, sway, hand tremor,
//! looking around) while `FakeLidar` produces real L2 packets with L2-like range noise and
//! a noisy, biased IMU mounted off-centre. Every packet goes through the same decoding path
//! as the app, into the odometry, and the output cloud is scored against the true surfaces.
//!
//!     cargo run --release -p lidar-kit --example odometry_bench [-- SECONDS [SEED]]
//!
//! "noise floor" is the same points placed with the true poses: what a perfect trajectory
//! would give. The difference between the two is the error caused by the odometry.

use glam::{Quat, Vec3};
use lidar_kit::odometry::{
    surface_thickness, HandheldConfig, HandheldOdometry, IcpOdometry, ImuSample, LioOdometry, LioTuning, Pose,
    TimedPoint,
};
use lidar_kit::sim::{walking_pose, FakeLidar, Scene, SimNoise};

use lidar_kit::filters::{self, FilterSettings};
use lidar_kit::{LidarPacket, LidarPoint, PacketFramer, Viewpoints};
use std::time::Instant;

const CLOCK: f64 = 1_000.0;
const STILL: f64 = 2.0;

/// Motion speed-up factor (SPEED env var), for stress tests.
fn speed() -> f64 {
    static S: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *S.get_or_init(|| std::env::var("SPEED").ok().and_then(|v| v.parse().ok()).unwrap_or(1.0))
}

/// CORRIDOR=1: a bare 15 x 5 x 5 m hall walked end to end and back, instead of the furnished room.
/// A made-up stress test for places with few features; it doesn't model any real scan.
fn corridor() -> bool {
    static C: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *C.get_or_init(|| std::env::var_os("CORRIDOR").is_some())
}

fn scene() -> Scene {
    if !corridor() {
        return Scene::default();
    }
    Scene {
        room: lidar_kit::sim::Aabb::new([-1.5, -2.5, -1.2], [13.5, 2.5, 3.8]),
        boxes: vec![
            (lidar_kit::sim::Aabb::new([3.0, 2.3, -1.2], [4.0, 2.5, 0.9]), 120.0), // door recess
            (lidar_kit::sim::Aabb::new([9.0, -2.5, -1.2], [9.6, -2.1, 3.8]), 90.0), // pilaster
        ],
    }
}

fn sim_pose(t: f64) -> Pose {
    let mut p = walking_pose(if t > STILL { STILL + (t - STILL) * speed() } else { t }, STILL);
    if corridor() {
        // Same gait and looking around, but along the hall: 12 m out and back at ≈0.5 m/s.
        let tau = ((t - STILL) * speed()).max(0.0);
        let s = 0.5 * (tau - 0.75 * (1.0 - (-tau / 0.75).exp()));
        let w = std::f64::consts::PI * s / 12.0;
        let heading = if w.sin() >= 0.0 { 0.0 } else { std::f32::consts::PI };
        let bob = p.translation.z;
        p.translation = Vec3::new((6.0 * (1.0 - w.cos())) as f32, 0.3 * (0.2 * tau).sin() as f32, bob);
        let look = 0.7 * (0.35 * tau).sin() as f32;
        let (_, pitch, roll) = p.rotation.to_euler(glam::EulerRot::ZYX);
        p.rotation = (Quat::from_axis_angle(Vec3::Z, heading + look)
            * Quat::from_axis_angle(Vec3::Y, pitch)
            * Quat::from_axis_angle(Vec3::X, roll))
        .normalize();
    }
    // SIDEWAYS=1: carry the lidar on its side, its −X axis pointing up (as in a real recording).
    static SIDEWAYS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *SIDEWAYS.get_or_init(|| std::env::var_os("SIDEWAYS").is_some()) {
        Pose::new(p.rotation * glam::Quat::from_rotation_y(std::f32::consts::FRAC_PI_2), p.translation)
    } else {
        p
    }
}

fn truth(t_lidar: f64) -> Pose {
    sim_pose(t_lidar - CLOCK)
}

struct Data {
    points: Vec<TimedPoint>,
    imu: Vec<ImuSample>,
    /// Packet boundaries in `points` (to feed packet by packet like the app).
    packets: Vec<usize>,
}

fn generate(seconds: f64, seed: u64, noise: SimNoise) -> Data {
    let mut lidar = FakeLidar::new(seed);
    lidar.scene = scene();
    lidar.clock_offset = CLOCK;
    lidar.noise = noise;
    let pose = sim_pose;
    let mut framer = PacketFramer::new();
    let mut recorder = std::env::var("DUMP")
        .ok()
        .map(|p| lidar_kit::recording::RawRecorder::create(std::path::Path::new(&p)).expect("create dump"));
    let imu_rate: f64 = std::env::var("IMU_HZ").ok().and_then(|v| v.parse().ok()).unwrap_or(250.0);
    let rate = 216.0;
    let (mut t_pts, mut t_imu) = (0.0f64, 0.0f64);
    let mut data = Data { points: Vec::new(), imu: Vec::new(), packets: Vec::new() };
    // Faults to test recovery: KNOCK=t0:dur:m/s² adds a jolt to the accelerometer;
    // BLACKOUT=t0:dur drops all point packets for a while (lidar covered / pointed at the sky).
    let window = |name: &str| -> Option<(f64, f64, f32)> {
        let v = std::env::var(name).ok()?;
        let f: Vec<f64> = v.split(':').map(|x| x.parse().expect("number")).collect();
        Some((f[0], f[0] + f[1], f.get(2).copied().unwrap_or(0.0) as f32))
    };
    let knock = window("KNOCK");
    let blackout = window("BLACKOUT");
    // IMU_DROP=t0:dur drops the IMU stream for a while (points keep coming).
    let imu_drop = window("IMU_DROP");
    // ACCEL_SCALE=sx,sy,sz: per-axis accelerometer scale error (a real L2 read 10.56 m/s² at rest).
    let accel_scale = std::env::var("ACCEL_SCALE").ok().map(|v| {
        let f: Vec<f32> = v.split(',').map(|x| x.parse().expect("number")).collect();
        Vec3::new(f[0], f[1], f[2])
    });
    while t_pts < seconds {
        while t_imu <= t_pts {
            if imu_drop.is_some_and(|(a, b, _)| t_imu >= a && t_imu < b) {
                t_imu += 1.0 / imu_rate;
                continue;
            }
            let bytes = lidar.imu_packet(t_imu, pose);
            if let Some(r) = recorder.as_mut() {
                r.write_at(t_imu, &bytes).unwrap();
            }
            framer.feed_with(&bytes, |p| {
                if let LidarPacket::Imu(imu) = p {
                    let mut s = ImuSample::from(&imu);
                    if let Some(k) = accel_scale {
                        s.accel *= k;
                    }
                    if let Some((a, b, m)) = knock {
                        if t_imu >= a && t_imu < b {
                            s.accel.x += m;
                        }
                    }
                    data.imu.push(s);
                }
            });
            t_imu += 1.0 / imu_rate;
        }
        let bytes = lidar.point_packet(t_pts, 1.0 / rate, pose);
        if blackout.is_some_and(|(a, b, _)| t_pts >= a && t_pts < b) {
            t_pts += 1.0 / rate;
            continue;
        }
        if let Some(r) = recorder.as_mut() {
            r.write_at(t_pts, &bytes).unwrap();
        }
        framer.feed_with(&bytes, |p| {
            if let LidarPacket::Points(pp) = p {
                pp.append_timed_points(&mut data.points, 0.0, 100.0);
                data.packets.push(data.points.len());
            }
        });
        t_pts += 1.0 / rate;
    }
    if let Some(r) = recorder {
        r.finish().unwrap();
    }
    data
}

struct Stats {
    rms: f32,
    p50: f32,
    p90: f32,
    p99: f32,
    within_2cm: f32,
}

fn stats(scene: &Scene, points: impl Iterator<Item = Vec3>) -> Stats {
    let mut d: Vec<f32> = points.map(|p| scene.distance(p)).collect();
    d.sort_by(f32::total_cmp);
    let n = d.len().max(1);
    let q = |f: f64| d[((n - 1) as f64 * f) as usize];
    Stats {
        rms: (d.iter().map(|x| x * x).sum::<f32>() / n as f32).sqrt(),
        p50: q(0.5),
        p90: q(0.9),
        p99: q(0.99),
        within_2cm: d.iter().filter(|&&x| x < 0.02).count() as f32 / n as f32,
    }
}

fn print_stats(name: &str, s: &Stats) {
    println!(
        "  {name:<22} RMS {:5.1} mm   p50 {:5.1}   p90 {:5.1}   p99 {:5.1} mm   within 2 cm {:5.1} %",
        s.rms * 1e3,
        s.p50 * 1e3,
        s.p90 * 1e3,
        s.p99 * 1e3,
        s.within_2cm * 100.0
    );
}

/// Rigid transform that best maps the estimate's world frame onto the truth frame.
fn align(poses: &[(f64, Pose)]) -> Pose {
    let mut q_sum = glam::Vec4::ZERO;
    let mut reference: Option<Quat> = None;
    for &(t, est) in poses {
        let q = (truth(t).rotation * est.rotation.inverse()).normalize();
        let r = *reference.get_or_insert(q);
        let q = if q.dot(r) < 0.0 { -q } else { q };
        q_sum += glam::Vec4::from(q);
    }
    let r = Quat::from_vec4(q_sum).normalize();
    let mut t_sum = Vec3::ZERO;
    for &(t, est) in poses {
        t_sum += truth(t).translation - r * est.translation;
    }
    Pose::new(r, t_sum / poses.len().max(1) as f32)
}

fn run(name: &str, data: &Data, scene: &Scene, make: &dyn Fn() -> HandheldOdometry) {
    let start = Instant::now();
    let mut odometry = make();
    let mut imu_index = 0;
    let mut begin = 0;
    for (k, &end) in data.packets.iter().enumerate() {
        let chunk = &data.points[begin..end];
        begin = end;
        let Some(last) = chunk.last() else { continue };
        while imu_index < data.imu.len() && data.imu[imu_index].time <= last.time {
            odometry.add_imu(&data.imu[imu_index]);
            imu_index += 1;
        }
        odometry.add_points(chunk);
        if k % 4 == 0 {
            odometry.process();
        }
    }
    odometry.flush();
    let elapsed = start.elapsed().as_secs_f64();
    let status = odometry.status().clone();

    let a = align(odometry.poses());
    let (mut sq, mut max_p, mut max_r) = (0.0f32, 0.0f32, 0.0f32);
    for &(t, est) in odometry.poses() {
        let e = a * est;
        let tr = truth(t);
        let d = (e.translation - tr.translation).length();
        sq += d * d;
        max_p = max_p.max(d);
        max_r = max_r.max(lidar_kit::odometry::quat_angle(e.rotation.inverse() * tr.rotation).to_degrees());
    }
    let n = odometry.poses().len().max(1);
    if std::env::var_os("TRACE").is_some() {
        for (k, &(t, est)) in odometry.poses().iter().enumerate().step_by(20) {
            let e = a * est;
            let tr = truth(t);
            let d = e.translation - tr.translation;
            let r = lidar_kit::odometry::quat_angle(e.rotation.inverse() * tr.rotation).to_degrees();
            println!(
                "    t={:5.1}  err ({:+6.1},{:+6.1},{:+6.1}) mm  rot {:.2}°  frame {k}",
                t - CLOCK,
                d.x * 1e3,
                d.y * 1e3,
                d.z * 1e3,
                r
            );
        }
        println!("    gyro bias {:?}", status.gyro_bias);
    }
    println!(
        "{name}: {} frames ({} degraded), {:.1} ms/frame, travelled {:.1} m",
        status.frames_processed,
        status.frames_degraded,
        elapsed * 1e3 / status.frames_processed.max(1) as f64,
        status.distance_travelled
    );
    println!(
        "  trajectory             RMS {:5.1} mm   max {:5.1} mm   max rot {:.2}°",
        (sq / n as f32).sqrt() * 1e3,
        max_p * 1e3,
        max_r
    );
    let out = odometry.output();
    let step = (out.len() / 400_000).max(1);
    print_stats("output cloud", &stats(scene, out.iter().step_by(step).map(|p: &LidarPoint| a.apply(p.position()))));
    let th = surface_thickness(out, 0.4);
    println!(
        "  surface thickness      median {:5.1} mm   p90 {:5.1} mm   ({} patches, no ground truth needed)",
        th.median * 1e3,
        th.p90 * 1e3,
        th.patches
    );
    // FILTERS=all (or e.g. strays,close,smooth=0.1,voxel=0.02): score each clean-up filter.
    if let Ok(spec) = std::env::var("FILTERS") {
        let out = odometry.into_parts();
        let viewpoints = Viewpoints::PerFrame { positions: out.trajectory, frame_of_point: out.point_frames };
        let mut settings = FilterSettings {
            drop_strays: false,
            prefer_close: false,
            smooth: false,
            voxel: false,
            ..Default::default()
        };
        let mut stages = Vec::new();
        let items: Vec<&str> = spec.split(',').collect();
        let items = if items.first() == Some(&"all") {
            [&["strays", "close", "smooth"][..], &items[1..]].concat()
        } else {
            items
        };
        for item in items {
            let (key, value) = item.split_once('=').map_or((item, None), |(k, v)| (k, v.parse::<f32>().ok()));
            let label = match key {
                "strays" => {
                    settings.drop_strays = true;
                    "+ drop strays".to_string()
                }
                "close" => {
                    settings.prefer_close = true;
                    "+ prefer close".to_string()
                }
                "smooth" => {
                    settings.smooth = true;
                    settings.smooth_radius = value.unwrap_or(0.1);
                    format!("+ smooth {:.0} cm", settings.smooth_radius * 100.0)
                }
                "voxel" => {
                    settings.voxel = true;
                    settings.voxel_size = value.unwrap_or(0.02);
                    format!("+ voxel {:.0} cm", settings.voxel_size * 100.0)
                }
                other => panic!("unknown filter {other}"),
            };
            stages.push((label, settings));
        }
        let never = std::sync::atomic::AtomicBool::new(false);
        for (label, settings) in stages {
            let (pts, report) = filters::apply(&out.points, &viewpoints, &settings, &never).unwrap();
            let step = (pts.len() / 400_000).max(1);
            print_stats(&label, &stats(scene, pts.iter().step_by(step).map(|p| a.apply(p.position()))));
            let th = surface_thickness(&pts, 0.4);
            println!(
                "  {:<22} {} points, thickness median {:.1} mm p90 {:.1} mm, {:.2} s",
                "",
                pts.len(),
                th.median * 1e3,
                th.p90 * 1e3,
                report.seconds
            );
        }
    }
}

fn main() {
    let mut args = std::env::args().skip(1);
    let seconds: f64 = args.next().and_then(|s| s.parse().ok()).unwrap_or(40.0);
    let seed: u64 = args.next().and_then(|s| s.parse().ok()).unwrap_or(1);
    let mut noise = SimNoise::default();
    // Experiments: NOISE=ideal | no_accel_bias | no_imu_offset | no_range
    for n in std::env::var("NOISE").unwrap_or_default().split(',') {
        match n {
            "ideal" => noise = SimNoise::IDEAL,
            "no_accel_bias" => noise.accel_bias = Vec3::ZERO,
            "no_gyro_bias" => noise.gyro_bias = Vec3::ZERO,
            "no_imu_offset" => noise.imu_offset = Vec3::ZERO,
            "no_range" => (noise.range_sigma, noise.range_sigma_per_m) = (0.0005, 0.0),
            "no_imu_noise" => (noise.gyro_sigma, noise.accel_sigma) = (0.0, 0.0),
            // Per-sample noise measured at rest on a real L2 (motor vibration included).
            "l2real" => (noise.gyro_sigma, noise.accel_sigma) = (0.063, 0.56),
            "l2gyro" => noise.gyro_sigma = 0.063,
            "l2accel" => noise.accel_sigma = 0.56,
            "" => {}
            _ => panic!("unknown NOISE option {n}"),
        }
    }
    let scene = scene();

    println!("Generating {seconds} s of walking ({STILL} s still) with L2-like noise, seed {seed}…");
    let mut data = generate(seconds, seed, noise);
    // Optional IMU clock offset (ms) to test sensitivity to timing errors.
    if let Some(ms) = std::env::var("IMU_LAG_MS").ok().and_then(|v| v.parse::<f64>().ok()) {
        for s in &mut data.imu {
            s.time += ms / 1000.0;
        }
        println!("IMU timestamps shifted by {ms} ms");
    }
    println!("{} points, {} IMU samples", data.points.len(), data.imu.len());

    let step = (data.points.len() / 400_000).max(1);
    let floor = stats(
        &scene,
        data.points
            .iter()
            .step_by(step)
            .filter(|tp| tp.point.position().length() > 0.5)
            .map(|tp| truth(tp.time).apply(tp.point.position())),
    );
    print_stats("noise floor (true poses)", &floor);
    let floor_cloud: Vec<LidarPoint> = data
        .points
        .iter()
        .filter(|tp| tp.point.position().length() > 0.5)
        .map(|tp| {
            let w = truth(tp.time).apply(tp.point.position());
            LidarPoint::new(w.x, w.y, w.z, tp.point.intensity)
        })
        .collect();
    let th = surface_thickness(&floor_cloud, 0.4);
    println!(
        "  surface thickness      median {:5.1} mm   p90 {:5.1} mm   ({} patches)",
        th.median * 1e3,
        th.p90 * 1e3,
        th.patches
    );
    println!();

    let which = std::env::var("ENGINES").unwrap_or_else(|_| "icp,lio".into());
    if which.contains("icp") {
        let mut config = HandheldConfig { use_imu: std::env::var_os("ICP_NO_IMU").is_none(), ..Default::default() };
        if let Some(f) = std::env::var("ICP_FRAME").ok().and_then(|v| v.parse().ok()) {
            config.frame_duration = f;
        }
        run("previous (gyro + point-to-point ICP)", &data, &scene, &|| {
            HandheldOdometry::Icp(Box::new(IcpOdometry::new(config.clone())))
        });
        println!();
    }
    if which.contains("lio") {
        let tuning = tuning_from_env();
        // FRAME=seconds overrides the frame duration.
        let mut config = HandheldConfig::default();
        if let Some(f) = std::env::var("FRAME").ok().and_then(|v| v.parse().ok()) {
            config.frame_duration = f;
        }
        run("lidar-inertial filter (point-to-plane)", &data, &scene, &|| {
            HandheldOdometry::Lio(Box::new(LioOdometry::with_tuning(config.clone(), tuning.clone())))
        });
    }
}

/// Tuning overrides for experiments, e.g. `LIO=scan_voxel=0.1,map_resolution=0.2`.
fn tuning_from_env() -> LioTuning {
    let mut t = LioTuning::default();
    for kv in std::env::var("LIO").unwrap_or_default().split(',').filter(|s| !s.is_empty()) {
        let (k, v) = kv.split_once('=').expect("key=value");
        let f: f64 = v.parse().expect("number");
        match k {
            "scan_voxel" => t.scan_voxel = f as f32,
            "map_resolution" => t.map_resolution = f as f32,
            "plane_threshold" => t.plane_threshold = f as f32,
            "lidar_sigma" => t.lidar_sigma = f,
            "gyro_cov" => t.gyro_cov = f,
            "accel_cov" => t.accel_cov = f,
            "gyro_bias_cov" => t.gyro_bias_cov = f,
            "accel_bias_cov" => t.accel_bias_cov = f,
            "max_iterations" => t.max_iterations = f as usize,
            _ => panic!("unknown tuning key {k}"),
        }
    }
    println!("tuning: {t:?}");
    t
}
