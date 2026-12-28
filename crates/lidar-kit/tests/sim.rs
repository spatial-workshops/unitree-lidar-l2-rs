//! End-to-end: simulated L2 bytes → framer → decoder → handheld odometry.

use lidar_kit::odometry::{
    surface_thickness, HandheldConfig, HandheldOdometry, HandheldPhase, ImuSample, Pose, TimedPoint,
};
use lidar_kit::sim::{handheld_pose, walking_pose, FakeLidar, SimNoise};
use lidar_kit::{LidarPacket, PacketFramer};

#[test]
fn simulated_packets_decode_onto_scene_surfaces() {
    let mut lidar = FakeLidar::new(1);
    let pose = |t: f64| handheld_pose(t, f64::INFINITY);
    let mut framer = PacketFramer::new();
    let mut stream = Vec::new();
    for i in 0..20 {
        stream.extend(lidar.point_packet(i as f64 / 216.0, 1.0 / 216.0, pose));
        stream.extend(lidar.imu_packet(i as f64 / 216.0, pose));
    }
    stream.extend(lidar.version_packet());
    stream.extend(FakeLidar::ack_packet(2, 0));
    // Feed in odd-sized pieces to exercise reassembly.
    let mut packets = Vec::new();
    for chunk in stream.chunks(333) {
        packets.extend(framer.feed(chunk));
    }
    let points: Vec<_> =
        packets.iter().filter_map(|p| if let LidarPacket::Points(p) = p { Some(p) } else { None }).collect();
    assert_eq!(points.len(), 20);
    assert_eq!(packets.iter().filter(|p| matches!(p, LidarPacket::Imu(_))).count(), 20);
    assert!(
        matches!(packets.iter().find(|p| matches!(p, LidarPacket::Version(_))), Some(LidarPacket::Version(v)) if v.name == "L2-SIM")
    );
    assert!(matches!(packets.last(), Some(LidarPacket::Ack(a)) if a.succeeded() && a.command_type == 2));

    let scene = &lidar.scene;
    for packet in points {
        for p in packet.points() {
            // Every point lies on (or within noise of) the room shell or a box.
            let v = glam::Vec3::new(p.x, p.y, p.z);
            let room = (v - scene.room.lo).min(scene.room.hi - v).min_element().abs();
            let boxes = scene.boxes.iter().map(|(b, _)| {
                let d = (b.lo - v).max(v - b.hi);
                d.max(glam::Vec3::ZERO).length() + d.max_element().min(0.0).abs()
            });
            let dist = boxes.fold(room, f32::min);
            assert!(dist < 0.02, "point {v} is {dist} m from any surface");
        }
    }
}

#[test]
fn odometry_tracks_simulated_packet_stream() {
    let mut lidar = FakeLidar::new(7);
    lidar.clock_offset = 500.0;
    let pose = |t: f64| handheld_pose(t, 2.0);
    let mut odometry = HandheldOdometry::new(HandheldConfig { lidar_inertial: true, ..Default::default() });
    let mut framer = PacketFramer::new();
    let (rate, imu_rate, seconds) = (216.0, 250.0, 12.0);
    let (mut t_pts, mut t_imu) = (0.0f64, 0.0f64);
    let mut timed: Vec<TimedPoint> = Vec::new();
    while t_pts < seconds {
        while t_imu <= t_pts {
            framer.feed_with(&lidar.imu_packet(t_imu, pose), |p| {
                if let LidarPacket::Imu(imu) = p {
                    odometry.add_imu(&ImuSample::from(&imu));
                }
            });
            t_imu += 1.0 / imu_rate;
        }
        framer.feed_with(&lidar.point_packet(t_pts, 1.0 / rate, pose), |p| {
            if let LidarPacket::Points(pp) = p {
                timed.clear();
                pp.append_timed_points(&mut timed, 0.0, 100.0);
                odometry.add_points(&timed);
                odometry.process();
            }
        });
        t_pts += 1.0 / rate;
    }
    odometry.flush();

    let status = odometry.status().clone();
    assert_eq!(status.phase, HandheldPhase::Tracking);
    let truth = pose(seconds);
    let err = (status.pose.translation - truth.translation).length();
    println!(
        "sim stream: {} frames, final position error {err:.3} m, travelled {:.2} m",
        status.frames_processed, status.distance_travelled
    );
    assert!(status.frames_processed > 50);
    assert!(err < 0.1, "final position error {err} m");
}

/// Streams simulated packets from `start` to `end` seconds into a fresh odometry.
fn run_stream(
    lidar: &mut FakeLidar,
    pose: impl Fn(f64) -> Pose + Copy,
    start: f64,
    end: f64,
    with_imu: bool,
) -> HandheldOdometry {
    run_stream_at(lidar, pose, start, end, if with_imu { 250.0 } else { 0.0 })
}

/// Like `run_stream`, with the IMU at `imu_rate` Hz (0 = no IMU).
fn run_stream_at(
    lidar: &mut FakeLidar,
    pose: impl Fn(f64) -> Pose + Copy,
    start: f64,
    end: f64,
    imu_rate: f64,
) -> HandheldOdometry {
    run_stream_with(lidar, pose, start, end, imu_rate, |_| {})
}

/// Like `run_stream_at`, passing every IMU sample through `tweak` first (to inject faults).
fn run_stream_with(
    lidar: &mut FakeLidar,
    pose: impl Fn(f64) -> Pose + Copy,
    start: f64,
    end: f64,
    imu_rate: f64,
    tweak: impl Fn(&mut ImuSample),
) -> HandheldOdometry {
    let config = HandheldConfig { lidar_inertial: true, ..Default::default() };
    run_stream_config(lidar, pose, start, end, imu_rate, tweak, config)
}

fn run_stream_config(
    lidar: &mut FakeLidar,
    pose: impl Fn(f64) -> Pose + Copy,
    start: f64,
    end: f64,
    imu_rate: f64,
    tweak: impl Fn(&mut ImuSample),
    config: HandheldConfig,
) -> HandheldOdometry {
    let with_imu = imu_rate > 0.0;
    let mut odometry = HandheldOdometry::new(config);
    let mut framer = PacketFramer::new();
    let rate = 216.0;
    let (mut t_pts, mut t_imu) = (start, start);
    let mut timed: Vec<TimedPoint> = Vec::new();
    while t_pts < end {
        while with_imu && t_imu <= t_pts {
            framer.feed_with(&lidar.imu_packet(t_imu, pose), |p| {
                if let LidarPacket::Imu(imu) = p {
                    let mut sample = ImuSample::from(&imu);
                    tweak(&mut sample);
                    odometry.add_imu(&sample);
                }
            });
            t_imu += 1.0 / imu_rate;
        }
        framer.feed_with(&lidar.point_packet(t_pts, 1.0 / rate, pose), |p| {
            if let LidarPacket::Points(pp) = p {
                timed.clear();
                pp.append_timed_points(&mut timed, 0.0, 100.0);
                odometry.add_points(&timed);
                odometry.process();
            }
        });
        t_pts += 1.0 / rate;
    }
    odometry.flush();
    odometry
}

#[test]
fn lidar_inertial_odometry_keeps_walls_sharp_on_a_noisy_walk() {
    let mut lidar = FakeLidar::new(3);
    lidar.clock_offset = 1000.0;
    lidar.noise = SimNoise::default();
    let pose = |t: f64| walking_pose(t, 2.0);
    let seconds = 15.0;
    let odometry = run_stream(&mut lidar, pose, 0.0, seconds, true);
    let status = odometry.status().clone();
    assert!(matches!(odometry, HandheldOdometry::Lio(_)));
    assert_eq!(status.phase, HandheldPhase::Tracking);
    assert!(!status.started_moving);
    let err = (status.pose.translation - pose(seconds).translation).length();
    let th = surface_thickness(odometry.output(), 0.4);
    println!(
        "noisy walk: {} frames, {:.2} m, final error {:.1} mm, thickness median {:.1} mm p90 {:.1} mm ({} patches)",
        status.frames_processed,
        status.distance_travelled,
        err * 1000.0,
        th.median * 1000.0,
        th.p90 * 1000.0,
        th.patches
    );
    assert!(status.distance_travelled > 5.0);
    assert!(err < 0.03, "final position error {err} m");
    // The simulated range noise alone gives ~11 mm.
    assert!(th.patches > 100);
    assert!(th.p90 < 0.016, "wall thickness p90 {} m", th.p90);
}

#[test]
fn recovers_from_a_jolt_instead_of_running_away() {
    // Half a second of 40 m/s² on one accelerometer axis (a knock, or a glitch in the IMU
    // stream). Unchecked, the velocity it adds carries the filter off the map, every later
    // frame fails to register, and the scan streaks away for hundreds of metres.
    let mut lidar = FakeLidar::new(11);
    lidar.clock_offset = 700.0;
    lidar.noise = SimNoise::default();
    let pose = |t: f64| walking_pose(t, 2.0);
    let seconds = 15.0;
    let knock = (700.0 + 8.0, 700.0 + 8.5);
    let odometry = run_stream_with(&mut lidar, pose, 0.0, seconds, 250.0, |s| {
        if s.time >= knock.0 && s.time < knock.1 {
            s.accel.x += 40.0;
        }
    });
    let status = odometry.status().clone();
    let err = (status.pose.translation - pose(seconds).translation).length();
    let th = surface_thickness(odometry.output(), 0.4);
    println!(
        "jolt: {} frames ({} not registered), {:.2} m, final error {:.1} mm, thickness p90 {:.1} mm",
        status.frames_processed,
        status.frames_degraded,
        status.distance_travelled,
        err * 1000.0,
        th.p90 * 1000.0
    );
    assert!(status.distance_travelled < 15.0, "travelled {} m", status.distance_travelled);
    assert!(!status.lost);
    assert!(err < 0.1, "final position error {err} m");
    assert!(th.p90 < 0.02, "wall thickness p90 {} m", th.p90);
}

#[test]
fn lidar_inertial_tracking_survives_a_drifting_gyro() {
    // On real scans (lidar on its side, turning while walking) the L2's gyro error grew to
    // ≈1 rad/s over a few seconds and could snap back to zero at once. A filter that takes the error for nearly constant
    // follows the gyro off the map.
    let mut lidar = FakeLidar::new(17);
    lidar.clock_offset = 300.0;
    lidar.noise = SimNoise::default();
    let pose = |t: f64| {
        let p = walking_pose(t, 2.0);
        Pose::new(p.rotation * glam::Quat::from_rotation_y(std::f32::consts::FRAC_PI_2), p.translation)
    };
    let seconds = 25.0;
    let odometry = run_stream_with(&mut lidar, pose, 0.0, seconds, 1000.0, |s| {
        let t = (s.time - 302.0).max(0.0);
        let drift = if t % 12.0 < 6.0 { t % 6.0 / 6.0 } else { -(t % 6.0) / 6.0 };
        s.gyro += glam::Vec3::new(0.93, 0.37, 0.0) * drift as f32;
    });
    assert!(matches!(odometry, HandheldOdometry::Lio(_)));
    let status = odometry.status().clone();
    // The map's heading is arbitrary, so compare distances from the start.
    let moved = (status.pose.translation - odometry.trajectory()[0]).length();
    let truth = (pose(seconds).translation - pose(0.0).translation).length();
    let th = surface_thickness(odometry.output(), 0.4);
    println!(
        "drifting gyro: {} frames ({} not registered), {:.2} m, moved {moved:.3} m (truth {truth:.3} m), thickness p90 {:.1} mm",
        status.frames_processed,
        status.frames_degraded,
        status.distance_travelled,
        th.p90 * 1e3
    );
    assert_eq!(status.frames_degraded, 0);
    assert!((moved - truth).abs() < 0.1, "moved {moved} m, truth {truth} m");
    assert!(th.p90 < 0.025, "wall thickness p90 {} m", th.p90);
}

#[test]
fn default_scan_matching_stays_in_the_room_on_a_long_sideways_walk() {
    // The app's default: gyro-aided scan matching, which never integrates the accelerometer.
    // A real L2's IMU (1 kHz, motor vibration), carried on its side, with a hard knock and a
    // 10% accelerometer scale error thrown in: the scan must stay in the room.
    let mut lidar = FakeLidar::new(13);
    lidar.clock_offset = 300.0;
    lidar.noise = SimNoise { gyro_sigma: 0.063, accel_sigma: 0.56, ..SimNoise::default() };
    let pose = |t: f64| {
        let p = walking_pose(t, 2.0);
        Pose::new(p.rotation * glam::Quat::from_rotation_y(std::f32::consts::FRAC_PI_2), p.translation)
    };
    let seconds = 30.0;
    let odometry = run_stream_config(
        &mut lidar,
        pose,
        0.0,
        seconds,
        1000.0,
        |s| {
            s.accel *= 1.1;
            if s.time >= 310.0 && s.time < 310.5 {
                s.accel.x += 40.0;
            }
        },
        HandheldConfig::default(),
    );
    assert!(matches!(odometry, HandheldOdometry::Icp(_)));
    let status = odometry.status().clone();
    let th = surface_thickness(odometry.output(), 0.4);
    // The output's heading is arbitrary, so test against a sphere around the start: no point
    // of the room is further than its farthest corner.
    let room = lidar.scene.room;
    let reach = room.lo.abs().max(room.hi.abs()).length() + 1.0;
    let outside = odometry.output().iter().filter(|p| p.position().length() > reach).count();
    println!(
        "scan matching, sideways: {} frames ({} not registered), {:.2} m, thickness p90 {:.1} mm, {} of {} points outside the room",
        status.frames_processed,
        status.frames_degraded,
        status.distance_travelled,
        th.p90 * 1e3,
        outside,
        odometry.output().len()
    );
    // The true path is about 17 m; jitter in the scan matches adds a little.
    assert!(status.distance_travelled < 30.0, "travelled {} m", status.distance_travelled);
    assert!((outside as f64) < 0.01 * odometry.output().len() as f64);
    assert!(th.p90 < 0.04, "wall thickness p90 {} m", th.p90);
}

#[test]
fn falls_back_to_lidar_only_without_imu() {
    let mut lidar = FakeLidar::new(5);
    lidar.clock_offset = 200.0;
    let pose = |t: f64| handheld_pose(t, 2.0);
    let odometry = run_stream(&mut lidar, pose, 0.0, 8.0, false);
    assert!(matches!(odometry, HandheldOdometry::Icp(_)));
    let status = odometry.status();
    assert_eq!(status.phase, HandheldPhase::Tracking);
    assert!(status.frames_processed > 50);
    // With the L2's real scan pattern (a 0.1 s frame sees only half a turn of the head),
    // scan matching alone drifts badly on waved motion, so don't check the final position;
    // check that the cloud stays locally consistent.
    let th = surface_thickness(odometry.output(), 0.4);
    let err = (status.pose.translation - pose(8.0).translation).length();
    println!("lidar-only: final error {:.2} m, thickness p90 {:.1} mm", err, th.p90 * 1e3);
    assert!(th.patches > 100);
    assert!(th.p90 < 0.04, "wall thickness p90 {} m", th.p90);
}

#[test]
fn notices_a_start_on_the_move() {
    let mut lidar = FakeLidar::new(9);
    lidar.clock_offset = 300.0;
    lidar.noise = SimNoise::default();
    let pose = |t: f64| walking_pose(t, 1.0);
    let odometry = run_stream(&mut lidar, pose, 4.0, 10.0, true);
    let status = odometry.status();
    assert!(status.started_moving);
    assert_eq!(status.phase, HandheldPhase::Tracking);
    // The odometry's origin is wherever tracking started, so compare frame-free quantities.
    let start = odometry.trajectory()[0];
    let moved = (status.pose.translation - start).length();
    // Tracking starts at the end of the 1 s initialization.
    let truth_moved = (pose(10.0).translation - pose(5.0).translation).length();
    println!("moving start: moved {moved:.3} m, truth {truth_moved:.3} m");
    assert!((moved - truth_moved).abs() < 0.1, "moved {moved} m, truth {truth_moved} m");
}

#[test]
fn a_still_start_with_real_l2_imu_noise_is_not_taken_for_motion() {
    // A real L2's IMU reads ≈0.06 rad/s and ≈0.6 m/s² of motor vibration per sample at rest,
    // at about 1 kHz. That must not trip the start-motion check or upset tracking.
    let mut lidar = FakeLidar::new(11);
    lidar.clock_offset = 700.0;
    lidar.noise = SimNoise { gyro_sigma: 0.063, accel_sigma: 0.56, ..SimNoise::default() };
    let pose = |t: f64| walking_pose(t, 2.0);
    let odometry = run_stream_at(&mut lidar, pose, 0.0, 10.0, 1000.0);
    let status = odometry.status();
    assert!(matches!(odometry, HandheldOdometry::Lio(_)));
    assert!(!status.started_moving);
    let err = (status.pose.translation - pose(10.0).translation).length();
    let th = surface_thickness(odometry.output(), 0.4);
    println!("real-noise walk: final error {:.1} mm, thickness p90 {:.1} mm", err * 1e3, th.p90 * 1e3);
    assert!(err < 0.03, "final position error {err} m");
    // About 1 mm above what a perfect gyro would allow: the filter leaves room for the real
    // one's drift (see `gyro_bias_cov`).
    assert!(th.p90 < 0.017, "wall thickness p90 {} m", th.p90);
}

#[test]
fn capture_levels_a_lidar_lying_on_its_side() {
    use lidar_kit::CaptureBuffer;
    // Cable up, dome sideways (the lidar's −X axis up), slightly off, standing still, with a
    // real L2's IMU vibration noise at 1 kHz.
    let mount = glam::Quat::from_rotation_y(std::f32::consts::FRAC_PI_2) * glam::Quat::from_rotation_x(0.1);
    let pose = move |_t: f64| Pose::new(mount, glam::Vec3::new(0.0, 0.0, 1.2));
    let mut lidar = FakeLidar::new(21);
    lidar.clock_offset = 50.0;
    lidar.noise =
        SimNoise { gyro_sigma: 0.063, accel_sigma: 0.56, accel_bias: glam::Vec3::ZERO, ..SimNoise::default() };
    let capture = CaptureBuffer::default();
    let mut framer = PacketFramer::new();
    let mut raw = Vec::new();
    capture.begin_scan();
    let (mut t_pts, mut t_imu) = (0.0f64, 0.0f64);
    while t_pts < 2.0 {
        while t_imu <= t_pts {
            framer.feed_with(&lidar.imu_packet(t_imu, pose), |p| capture.ingest(&p));
            t_imu += 0.001;
        }
        framer.feed_with(&lidar.point_packet(t_pts, 1.0 / 216.0, pose), |p| {
            if let LidarPacket::Points(pp) = &p {
                raw.extend(pp.points_in_range(0.05, 100.0));
            }
            capture.ingest(&p);
        });
        t_pts += 1.0 / 216.0;
    }
    let levelled = capture.end_scan();
    assert_eq!(levelled.len(), raw.len());
    // Height above or below the sensor must match the truth (heading is free).
    let mut dz: Vec<f32> =
        levelled.iter().zip(&raw).map(|(l, r)| (l.z - (mount * glam::Vec3::new(r.x, r.y, r.z)).z).abs()).collect();
    dz.sort_by(f32::total_cmp);
    let (median, p99) = (dz[dz.len() / 2], dz[dz.len() * 99 / 100]);
    println!("levelling: median height error {:.1} mm, p99 {:.1} mm", median * 1e3, p99 * 1e3);
    // Without accelerometer bias; a real bias of b m/s² tilts the result by about b / 9.8 rad.
    assert!(p99 < 0.015, "p99 height error {p99} m");

    // The live window is levelled too.
    let r = capture.live_levelling().expect("levelling active");
    let up = r.inverse() * glam::Vec3::Z;
    let truth = mount.inverse() * glam::Vec3::Z;
    assert!(up.angle_between(truth) < 0.02, "live up {up:?} vs {truth:?}");
}
