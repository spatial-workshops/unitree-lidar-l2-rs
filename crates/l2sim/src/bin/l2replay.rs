//! `l2replay`: reprocesses a raw recording (`.l2raw`) through the handheld odometry offline,
//! reports how sharp the result is, and optionally writes it as PLY. Use it to compare
//! settings on real data, e.g. the IMU time offset:
//!
//!     l2replay scan.l2raw --ply scan.ply
//!     l2replay scan.l2raw --compare
//!     l2replay scan.l2raw --sweep-imu-offset -10:10:2.5
//!     l2replay scan.l2raw --inspect      # IMU diagnostics: rate, clock, units, axes
//!     l2replay still.l2raw --static      # the sensor's own noise floor (lidar not moved)
//!     l2replay scan.l2raw --filters all  # what each clean-up filter does to sharpness
//!
//! The recording should start with the lidar held still for a second, like a handheld scan.

use lidar_kit::filters::{self, FilterSettings};
use lidar_kit::odometry::{
    surface_thickness, HandheldConfig, HandheldOdometry, IcpOdometry, ImuSample, LioOdometry, LioTuning, TimedPoint,
};
use lidar_kit::{ply, LidarPacket, LidarPoint, PacketFramer, Viewpoints};
use std::path::PathBuf;
use std::sync::atomic::AtomicBool;
use std::time::{Duration, Instant, SystemTime};

const USAGE: &str = "usage: l2replay FILE.l2raw [options]

  --ply OUT.ply              write the registered cloud
  --engine gyro|lio|icp      gyro-aided scan matching (default, as in the app),
                             the lidar-inertial filter (the app's experimental option),
                             or lidar-only scan matching (IMU ignored)
  --compare                  run all three and compare
  --static                   for a recording with the lidar NOT moving: measure wall
                             thickness of the raw points with no tracking at all, which is
                             the sensor's own noise floor in that room
  --inspect                  diagnose the IMU stream: rate, timestamps, readings at rest,
                             and the gyro checked against lidar-only tracking (units, axes,
                             time offset)
  --imu-offset MS            shift IMU timestamps by MS milliseconds
  --sweep-imu-offset A:B:S   try IMU offsets from A to B ms in steps of S, report the sharpest
  --skip S                   ignore the first S seconds of the recording
  --duration S               process at most S seconds
  --max-range M              ignore returns beyond M metres (default 40)
  --tune key=value           filter tuning, e.g. --tune scan_voxel=0.15 (repeatable)
  --filters LIST             run the app's clean-up filters on the result and report the
                             sharpness after each one. LIST is `all` (the app's defaults) or
                             comma-separated: strays, intensity=N, close, smooth=RADIUS_M,
                             voxel=SIZE_M, e.g. --filters strays,close,smooth=0.1
                             With --ply, the filtered cloud is written.";

struct Opts {
    file: PathBuf,
    ply: Option<PathBuf>,
    engine: String,
    compare: bool,
    inspect: bool,
    still: bool,
    imu_offset_ms: f64,
    sweep: Option<(f64, f64, f64)>,
    skip: f64,
    duration: f64,
    max_range: f32,
    tuning: LioTuning,
    filters: Option<FilterSettings>,
}

fn usage() -> ! {
    eprintln!("{USAGE}");
    std::process::exit(2)
}

fn parse() -> Opts {
    let mut args = std::env::args().skip(1);
    let mut o = Opts {
        file: PathBuf::new(),
        ply: None,
        engine: "gyro".into(),
        compare: false,
        inspect: false,
        still: false,
        imu_offset_ms: 0.0,
        sweep: None,
        skip: 0.0,
        duration: f64::INFINITY,
        max_range: 40.0,
        tuning: LioTuning::default(),
        filters: None,
    };
    let mut file = None;
    while let Some(a) = args.next() {
        let mut val = || args.next().unwrap_or_else(|| usage());
        let num = |s: String| s.parse::<f64>().unwrap_or_else(|_| usage());
        match a.as_str() {
            "-h" | "--help" => {
                println!("{USAGE}");
                std::process::exit(0)
            }
            "--ply" => o.ply = Some(val().into()),
            "--engine" => {
                o.engine = val();
                if !["gyro", "lio", "icp"].contains(&o.engine.as_str()) {
                    usage()
                }
            }
            "--compare" => o.compare = true,
            "--inspect" => o.inspect = true,
            "--static" => o.still = true,
            "--imu-offset" => o.imu_offset_ms = num(val()),
            "--sweep-imu-offset" => {
                let v: Vec<f64> = val().split(':').map(|x| x.parse().unwrap_or_else(|_| usage())).collect();
                if v.len() != 3 || v[2] <= 0.0 {
                    usage();
                }
                o.sweep = Some((v[0], v[1], v[2]));
            }
            "--skip" => o.skip = num(val()),
            "--duration" => o.duration = num(val()),
            "--max-range" => o.max_range = num(val()) as f32,
            "--filters" => {
                o.filters = Some(parse_filters(&val()).unwrap_or_else(|e| {
                    eprintln!("l2replay: --filters: {e}");
                    usage()
                }))
            }
            "--tune" => {
                let kv = val();
                let (k, v) = kv.split_once('=').unwrap_or_else(|| usage());
                let f: f64 = v.parse().unwrap_or_else(|_| usage());
                let t = &mut o.tuning;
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
                    _ => usage(),
                }
            }
            s if s.starts_with('-') => usage(),
            s => file = Some(PathBuf::from(s)),
        }
    }
    o.file = file.unwrap_or_else(|| usage());
    o
}

struct Data {
    /// Points per datagram (in arrival order) and IMU samples.
    packets: Vec<Vec<TimedPoint>>,
    imu: Vec<(usize, ImuSample)>,
    seconds: f64,
    /// Raw IMU packets: (receive time, seq, quaternion as sent).
    imu_raw: Vec<(f64, u32, [f32; 4])>,
    /// Point packets: (receive time, stamp of the first sample).
    point_stamps: Vec<(f64, f64)>,
    /// Other packet types seen: (type, count).
    other: std::collections::BTreeMap<u32, usize>,
}

fn load(o: &Opts) -> std::io::Result<Data> {
    let records = lidar_kit::recording::read_recording(&o.file)?;
    let mut framer = PacketFramer::new();
    let mut data = Data {
        packets: Vec::new(),
        imu: Vec::new(),
        seconds: 0.0,
        imu_raw: Vec::new(),
        point_stamps: Vec::new(),
        other: Default::default(),
    };
    for (t, bytes) in &records {
        if *t < o.skip || *t > o.skip + o.duration {
            continue;
        }
        data.seconds = t - o.skip;
        framer.reset();
        framer.feed_with(bytes, |p| match p {
            LidarPacket::Points(pp) => {
                data.point_stamps.push((*t, pp.info.timestamp()));
                let mut v = Vec::with_capacity(pp.point_count());
                pp.append_timed_points(&mut v, 0.0, 100.0);
                data.packets.push(v);
            }
            LidarPacket::Imu(imu) => {
                data.imu_raw.push((*t, imu.info.seq, imu.quaternion));
                data.imu.push((data.packets.len(), ImuSample::from(&imu)))
            }
            LidarPacket::Other { packet_type, .. } => *data.other.entry(packet_type).or_default() += 1,
            LidarPacket::Version(_) => *data.other.entry(lidar_kit::protocol::packet_type::VERSION).or_default() += 1,
            LidarPacket::Ack(_) => *data.other.entry(lidar_kit::protocol::packet_type::ACK).or_default() += 1,
        });
    }
    Ok(data)
}

struct Outcome {
    odometry: HandheldOdometry,
    seconds: f64,
}

fn run(data: &Data, o: &Opts, engine: &str, imu_offset_ms: f64) -> Outcome {
    run_with(data, o, engine, imu_offset_ms, |_| {})
}

fn run_with(
    data: &Data,
    o: &Opts,
    engine: &str,
    imu_offset_ms: f64,
    adjust: impl FnOnce(&mut HandheldConfig),
) -> Outcome {
    let mut config = HandheldConfig {
        max_range: o.max_range,
        imu_time_offset: imu_offset_ms / 1000.0,
        use_imu: engine != "icp",
        lidar_inertial: engine == "lio",
        ..Default::default()
    };
    adjust(&mut config);
    let mut odometry = if engine != "lio" {
        HandheldOdometry::Icp(Box::new(IcpOdometry::new(config)))
    } else {
        HandheldOdometry::Lio(Box::new(LioOdometry::with_tuning(config, o.tuning.clone())))
    };
    let start = Instant::now();
    let mut imu = data.imu.iter().peekable();
    for (k, pts) in data.packets.iter().enumerate() {
        while let Some((_, s)) = imu.next_if(|(at, _)| *at <= k) {
            odometry.add_imu(s);
        }
        odometry.add_points(pts);
        if k % 4 == 0 {
            odometry.process();
        }
    }
    for (_, s) in imu {
        odometry.add_imu(s);
    }
    odometry.flush();
    Outcome { odometry, seconds: start.elapsed().as_secs_f64() }
}

fn report(name: &str, out: &Outcome) -> f32 {
    let s = out.odometry.status();
    let th = surface_thickness(out.odometry.output(), 0.4);
    println!(
        "{name}: {} frames ({} not registered), {:.1} m travelled, {} points, {:.1} ms/frame",
        s.frames_processed,
        s.frames_degraded,
        s.distance_travelled,
        out.odometry.output().len(),
        out.seconds * 1e3 / s.frames_processed.max(1) as f64
    );
    println!(
        "  surface thickness: median {:.1} mm, p90 {:.1} mm over {} flat patches",
        th.median * 1e3,
        th.p90 * 1e3,
        th.patches
    );
    th.median
}

fn main() {
    let o = parse();
    let data = match load(&o) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("l2replay: {}: {e}", o.file.display());
            std::process::exit(1)
        }
    };
    let n_points: usize = data.packets.iter().map(|p| p.len()).sum();
    println!(
        "{}: {:.0} s, {} point packets ({} points), {} IMU samples",
        o.file.display(),
        data.seconds,
        data.packets.len(),
        n_points,
        data.imu.len()
    );
    if !data.other.is_empty() {
        let list: Vec<String> = data.other.iter().map(|(t, n)| format!("type {t} × {n}")).collect();
        println!("  other packets: {}", list.join(", "));
    }
    if data.imu.is_empty() {
        println!(
            "  (no IMU data: only lidar-only tracking is possible. The lidar's work mode has its IMU\n   \
             switched off; turn it on with Device › Lidar settings in the app, or `l2probe --work-mode 0`.)"
        );
    }

    if o.inspect {
        inspect(&data, &o);
        return;
    }
    if o.still {
        let max2 = o.max_range * o.max_range;
        let points: Vec<lidar_kit::LidarPoint> = data
            .packets
            .iter()
            .flatten()
            .map(|tp| tp.point)
            .filter(|p| p.position().length_squared() <= max2)
            .collect();
        let th = surface_thickness(&points, 0.4);
        println!(
            "static (no tracking): {} points; surface thickness median {:.1} mm, p90 {:.1} mm over {} flat patches",
            points.len(),
            th.median * 1e3,
            th.p90 * 1e3,
            th.patches
        );
        println!(
            "  This is the sensor's own noise in this room. A handheld scan of the same room can't be \
             sharper than this; if it's close, the remaining fuzz is range noise, not motion."
        );
        if let Some(f) = &o.filters {
            let filtered = run_filters(&points, &Viewpoints::Fixed(glam::Vec3::ZERO), f);
            write_ply(&o, &filtered, data.seconds);
        }
        return;
    }
    if let Some((a, b, step)) = o.sweep {
        let mut best = (f32::INFINITY, 0.0);
        let mut ms = a;
        while ms <= b + 1e-9 {
            let out = run(&data, &o, if o.engine == "icp" { "gyro" } else { &o.engine }, ms);
            let m = report(&format!("IMU offset {ms:+.1} ms"), &out);
            if m < best.0 {
                best = (m, ms);
            }
            ms += step;
        }
        println!("Sharpest with IMU offset {:+.1} ms (median thickness {:.1} mm)", best.1, best.0 * 1e3);
        return;
    }

    let engines: Vec<&str> = if o.compare { vec!["icp", "gyro", "lio"] } else { vec![o.engine.as_str()] };
    let mut last = None;
    for engine in engines {
        let name = match engine {
            "icp" => "lidar-only ICP",
            "gyro" => "gyro + ICP (default)",
            _ => "lidar-inertial filter",
        };
        let out = run(&data, &o, engine, o.imu_offset_ms);
        report(name, &out);
        last = Some(out);
    }
    let Some(out) = last else { return };
    let out = out.odometry.into_parts();
    let points = match &o.filters {
        Some(f) => {
            let viewpoints = Viewpoints::PerFrame { positions: out.trajectory, frame_of_point: out.point_frames };
            run_filters(&out.points, &viewpoints, f)
        }
        None => out.points,
    };
    write_ply(&o, &points, data.seconds);
}

fn write_ply(o: &Opts, points: &[LidarPoint], seconds: f64) {
    let Some(path) = &o.ply else { return };
    let duration = Duration::from_secs_f64(seconds).as_secs_f64();
    match ply::write_points(points, SystemTime::now(), duration, path) {
        Ok(()) => println!("Wrote {} points to {}", points.len(), path.display()),
        Err(e) => {
            eprintln!("l2replay: cannot write {}: {e}", path.display());
            std::process::exit(1)
        }
    }
}

fn parse_filters(spec: &str) -> Result<FilterSettings, String> {
    if spec == "all" || spec == "default" {
        return Ok(FilterSettings::default());
    }
    let mut f =
        FilterSettings { drop_strays: false, prefer_close: false, smooth: false, voxel: false, ..Default::default() };
    for item in spec.split(',').map(str::trim).filter(|s| !s.is_empty()) {
        let (key, value) = item.split_once('=').map_or((item, None), |(k, v)| (k, Some(v)));
        let num = |v: Option<&str>, default: f32| -> Result<f32, String> {
            v.map_or(Ok(default), |v| v.parse().map_err(|_| format!("bad number in `{item}`")))
        };
        match key {
            "strays" => f.drop_strays = true,
            "intensity" => {
                f.drop_strays = true;
                f.min_intensity = num(value, 5.0)?;
            }
            "close" => f.prefer_close = true,
            "smooth" => {
                f.smooth = true;
                f.smooth_radius = num(value, f.smooth_radius)?;
            }
            "voxel" => {
                f.voxel = true;
                f.voxel_size = num(value, f.voxel_size)?;
            }
            _ => return Err(format!("unknown filter `{key}`")),
        }
    }
    Ok(f)
}

/// Runs the filters one stage at a time, reporting sharpness after each; returns the result.
fn run_filters(points: &[LidarPoint], viewpoints: &Viewpoints, f: &FilterSettings) -> Vec<LidarPoint> {
    let thickness = |pts: &[LidarPoint]| {
        let th = surface_thickness(pts, 0.4);
        format!("median {:.1} mm, p90 {:.1} mm", th.median * 1e3, th.p90 * 1e3)
    };
    println!("clean-up filters:");
    println!("  {:<34} {:>10} points   {}", "original", points.len(), thickness(points));
    let off = FilterSettings { drop_strays: false, prefer_close: false, smooth: false, voxel: false, ..*f };
    let mut stages: Vec<(String, FilterSettings)> = Vec::new();
    let mut cumulative = off;
    if f.drop_strays {
        cumulative.drop_strays = true;
        let label = if f.min_intensity > 0.0 {
            format!("+ drop strays (intensity < {})", f.min_intensity)
        } else {
            "+ drop strays".into()
        };
        stages.push((label, cumulative));
    }
    if f.prefer_close {
        cumulative.prefer_close = true;
        stages.push(("+ prefer close measurements".into(), cumulative));
    }
    if f.smooth {
        cumulative.smooth = true;
        stages.push((format!("+ surface smoothing ({:.0} cm)", f.smooth_radius * 100.0), cumulative));
    }
    if f.voxel {
        cumulative.voxel = true;
        stages.push((format!("+ voxel averaging ({:.0} cm)", f.voxel_size * 100.0), cumulative));
    }
    let never = AtomicBool::new(false);
    let mut result = points.to_vec();
    for (label, settings) in stages {
        let (out, report) = filters::apply(points, viewpoints, &settings, &never).expect("not cancelled");
        let mut note = format!("{:.2} s", report.seconds);
        if report.intensity_skipped {
            note += ", intensity cutoff skipped (most points are weaker)";
        }
        if report.prefer_close_skipped {
            note += ", prefer-close skipped (no sensor positions)";
        }
        println!("  {label:<34} {:>10} points   {}   ({note})", out.len(), thickness(&out));
        result = out;
    }
    result
}

// ---------------------------------------------------------------------------
// --inspect
// ---------------------------------------------------------------------------

fn percentile(v: &mut [f64], q: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * q).round() as usize]
}

fn inspect(data: &Data, o: &Opts) {
    let shift = o.imu_offset_ms / 1000.0;
    let imu: Vec<ImuSample> = data.imu.iter().map(|(_, s)| ImuSample { time: s.time + shift, ..*s }).collect();
    if imu.is_empty() {
        println!("no IMU samples to inspect");
        return;
    }
    println!("\n== IMU timing ==");
    let span = imu.last().unwrap().time - imu[0].time;
    let mut dts: Vec<f64> = imu.windows(2).map(|w| w[1].time - w[0].time).collect();
    let zero = dts.iter().filter(|d| **d == 0.0).count();
    let back = dts.iter().filter(|d| **d < 0.0).count();
    let big = dts.iter().filter(|d| **d > 0.02).count();
    let seq_steps: Vec<i64> = data.imu_raw.windows(2).map(|w| w[1].1 as i64 - w[0].1 as i64).collect();
    let seq_dup = seq_steps.iter().filter(|d| **d == 0).count();
    let seq_gap = seq_steps.iter().filter(|d| **d > 1).count();
    println!(
        "{} samples over {:.2} s by timestamp = {:.0} Hz; {} received over {:.2} s of recording",
        imu.len(),
        span,
        (imu.len() - 1) as f64 / span.max(1e-9),
        imu.len(),
        data.imu_raw.last().unwrap().0 - data.imu_raw[0].0
    );
    println!(
        "timestamp steps: min {:.6} p10 {:.6} median {:.6} p90 {:.6} max {:.6} s",
        percentile(&mut dts.clone(), 0.0),
        percentile(&mut dts.clone(), 0.1),
        percentile(&mut dts.clone(), 0.5),
        percentile(&mut dts.clone(), 0.9),
        percentile(&mut dts, 1.0)
    );
    println!("  {zero} repeated timestamps, {back} going backwards, {big} gaps > 20 ms");
    println!("  sequence numbers: {seq_dup} repeated, {seq_gap} jumps (point packets share the counter)");
    let first: Vec<String> = imu.iter().take(8).map(|s| format!("{:.6}", s.time - imu[0].time)).collect();
    println!("  first timestamps (relative): {}", first.join(" "));

    // Clock: receive time minus stamp, for IMU and for points.
    let mut imu_lag: Vec<f64> = data.imu_raw.iter().zip(&imu).map(|(r, s)| r.0 - s.time).collect();
    let mut pt_lag: Vec<f64> = data.point_stamps.iter().map(|(t, st)| t - st).collect();
    let (il, pl) = (percentile(&mut imu_lag, 0.5), percentile(&mut pt_lag, 0.5));
    println!(
        "clocks: point stamps {:.3}–{:.3}, IMU stamps {:.3}–{:.3}; IMU stamps run {:+.1} ms relative to point stamps (by arrival)",
        data.point_stamps.first().map_or(f64::NAN, |p| p.1),
        data.point_stamps.last().map_or(f64::NAN, |p| p.1),
        imu[0].time,
        imu.last().unwrap().time,
        (pl - il) * 1e3
    );

    println!("\n== Readings ==");
    let still: Vec<&ImuSample> = imu.iter().filter(|s| s.time - imu[0].time < 1.0).collect();
    let n = still.len() as f32;
    let mg = still.iter().map(|s| s.gyro).sum::<glam::Vec3>() / n;
    let ma = still.iter().map(|s| s.accel).sum::<glam::Vec3>() / n;
    let sg = (still.iter().map(|s| (s.gyro - mg).length_squared()).sum::<f32>() / n).sqrt();
    let sa = (still.iter().map(|s| (s.accel - ma).length_squared()).sum::<f32>() / n).sqrt();
    println!("first second ({} samples): gyro mean {:.4?} spread {:.4}", still.len(), mg.to_array(), sg);
    let owned: Vec<ImuSample> = still.iter().map(|s| **s).collect();
    let ws = LioOdometry::window_spread(&owned, 0.1);
    println!(
        "  gyro spread of 0.1 s averages {:.4} rad/s: the start counts as {} (threshold {})",
        ws,
        if ws > lidar_kit::odometry::START_MOTION_THRESHOLD { "MOVING" } else { "still" },
        lidar_kit::odometry::START_MOTION_THRESHOLD
    );
    println!("  accel mean {:.3?} |a| {:.3} spread {:.3}", ma.to_array(), ma.length(), sa);
    let mut gn: Vec<f64> = imu.iter().map(|s| s.gyro.length() as f64).collect();
    let mut an: Vec<f64> = imu.iter().map(|s| s.accel.length() as f64).collect();
    println!(
        "whole recording: |gyro| median {:.3} p99 {:.3} max {:.3}; |accel| median {:.2} p1 {:.2} p99 {:.2} max {:.2}",
        percentile(&mut gn.clone(), 0.5),
        percentile(&mut gn.clone(), 0.99),
        percentile(&mut gn, 1.0),
        percentile(&mut an.clone(), 0.5),
        percentile(&mut an.clone(), 0.01),
        percentile(&mut an.clone(), 0.99),
        percentile(&mut an, 1.0)
    );
    let q = data.imu_raw[0].2;
    let qn = q.iter().map(|v| v * v).sum::<f32>().sqrt();
    println!("  first quaternion as sent {:.4?} (norm {:.4})", q, qn);

    println!("\n== Gyro vs lidar-only tracking ==");
    // Lidar-only tracking without deskew: each pose then describes the middle of its frame.
    let icp = run_with(data, o, "icp", 0.0, |c| c.deskew = false);
    let half_frame = HandheldConfig::default().frame_duration / 2.0;
    let poses: Vec<(f64, lidar_kit::odometry::Pose)> =
        icp.odometry.poses().iter().map(|(t, p)| (t - half_frame, *p)).collect();
    if poses.len() < 20 {
        println!("too few frames");
        return;
    }
    // Angular velocity from consecutive lidar poses, in the lidar frame.
    let rates: Vec<(f64, f64, glam::Vec3)> = poses
        .windows(2)
        .filter_map(|w| {
            let dt = w[1].0 - w[0].0;
            (dt > 0.01).then(|| {
                let rel = w[0].1.rotation.inverse() * w[1].1.rotation;
                (w[0].0, w[1].0, rel.to_scaled_axis() / dt as f32)
            })
        })
        .collect();
    let mean_gyro = |a: f64, b: f64| -> Option<glam::Vec3> {
        let i0 = imu.partition_point(|s| s.time < a);
        let i1 = imu.partition_point(|s| s.time < b);
        (i1 > i0).then(|| imu[i0..i1].iter().map(|s| s.gyro).sum::<glam::Vec3>() / (i1 - i0) as f32)
    };
    type M3 = [[f64; 3]; 3];
    let corr = |lag: f64| -> Option<(M3, M3, usize)> {
        let mut pairs = Vec::new();
        for (a, b, w) in &rates {
            if let Some(g) = mean_gyro(a + lag, b + lag) {
                pairs.push((g.as_dvec3(), w.as_dvec3()));
            }
        }
        if pairs.len() < 20 {
            return None;
        }
        let n = pairs.len() as f64;
        let mut c = [[0.0; 3]; 3];
        let mut slope = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                let (mg, mw) =
                    (pairs.iter().map(|p| p.0[i]).sum::<f64>() / n, pairs.iter().map(|p| p.1[j]).sum::<f64>() / n);
                let (mut sgw, mut sgg, mut sww) = (0.0f64, 0.0f64, 0.0f64);
                for p in &pairs {
                    let (g, w) = (p.0[i] - mg, p.1[j] - mw);
                    sgw += g * w;
                    sgg += g * g;
                    sww += w * w;
                }
                c[i][j] = sgw / (sgg * sww).sqrt().max(1e-12);
                // gyro = scale × lidar rate. Regress the noisier lidar rate on the gyro and
                // invert, so lidar noise doesn't bias the scale towards zero.
                slope[i][j] = sgg / sgw;
            }
        }
        Some((c, slope, pairs.len()))
    };
    let mut best: Option<(f64, f64)> = None;
    for k in -100..=100 {
        let lag = k as f64 * 0.002;
        if let Some((c, _, _)) = corr(lag) {
            let score: f64 = (0..3).map(|i| c[i].iter().fold(0.0f64, |m, v| m.max(v.abs()))).sum();
            if best.is_none_or(|b| score > b.1) {
                best = Some((lag, score));
            }
        }
    }
    let Some((lag, _)) = best else {
        println!("not enough overlap between gyro and lidar poses");
        return;
    };
    let (c, slope, n) = corr(lag).unwrap();
    println!(
        "best match with the gyro shifted by {:+.0} ms ({} frame pairs): IMU stamps are {:.0} ms {}; \
         --imu-offset {:+.0} would correct it",
        lag * 1e3,
        n,
        lag.abs() * 1e3,
        if lag >= 0.0 { "late" } else { "early" },
        (o.imu_offset_ms - lag * 1e3)
    );
    println!("correlation (rows: gyro x,y,z; columns: lidar rotation x,y,z):");
    for row in &c {
        println!("  {:+.2} {:+.2} {:+.2}", row[0], row[1], row[2]);
    }
    for (i, axis) in ["x", "y", "z"].iter().enumerate() {
        let j = (0..3).max_by(|&a, &b| c[i][a].abs().total_cmp(&c[i][b].abs())).unwrap();
        println!("  gyro {axis} ≈ {:+.3} × lidar {} (corr {:+.2})", slope[i][j], ["x", "y", "z"][j], c[i][j]);
    }

    // Full fit: lidar rate = N · gyro (the gyro is the cleaner side), so gyro = N⁻¹ · lidar
    // rate. Split N⁻¹ into a rotation (IMU frame vs lidar frame) and per-axis scales.
    let mut pairs = Vec::new();
    for (a, b, w) in &rates {
        if let Some(g) = mean_gyro(a + lag, b + lag) {
            pairs.push((g.as_dvec3(), w.as_dvec3()));
        }
    }
    let (mut wg, mut gg) = (glam::DMat3::ZERO, glam::DMat3::ZERO);
    for (g, w) in &pairs {
        wg += outer(*w, *g);
        gg += outer(*g, *g);
    }
    if gg.determinant().abs() > 1e-12 && wg.determinant().abs() > 1e-12 {
        let n_mat = wg * gg.inverse();
        let m = n_mat.inverse(); // gyro = m · lidar rate
                                 // Polar decomposition m = R·S by iteration.
        let mut r = m;
        for _ in 0..50 {
            r = (r + r.inverse().transpose()) * 0.5;
        }
        let s_mat = r.transpose() * m;
        let q = glam::DQuat::from_mat3(&r);
        let (axis, angle) = q.to_axis_angle();
        println!(
            "full fit: the gyro frame is rotated {:.1}° about ({:+.2}, {:+.2}, {:+.2}) from the lidar frame{}",
            angle.to_degrees(),
            axis.x,
            axis.y,
            axis.z,
            if r.determinant() < 0.0 { " (and mirrored!)" } else { "" }
        );
        println!("  gyro scale per axis ≈ {:.2}, {:.2}, {:.2}", s_mat.x_axis.x, s_mat.y_axis.y, s_mat.z_axis.z);
    }
    println!("(expected for a healthy L2: identity correlation, scales ≈ +1.0, rotation near 0°, shift near 0)");
}

fn outer(a: glam::DVec3, b: glam::DVec3) -> glam::DMat3 {
    glam::DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}
