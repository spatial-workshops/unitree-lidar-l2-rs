//! `l2replay`: reprocesses a raw recording (`.l2raw`) through the handheld odometry offline,
//! reports how sharp the result is, and optionally writes it as PLY. Use it to compare
//! settings on real data, e.g. the IMU time offset:
//!
//!     l2replay scan.l2raw --ply scan.ply
//!     l2replay scan.l2raw --compare
//!     l2replay scan.l2raw --sweep-imu-offset -10:10:2.5
//!
//! The recording should start with the lidar held still for a second, like a handheld scan.

use lidar_kit::odometry::{
    surface_thickness, HandheldConfig, HandheldOdometry, IcpOdometry, ImuSample, LioOdometry, LioTuning, TimedPoint,
};
use lidar_kit::{ply, LidarPacket, PacketFramer};
use std::path::PathBuf;
use std::time::{Duration, Instant, SystemTime};

const USAGE: &str = "usage: l2replay FILE.l2raw [options]

  --ply OUT.ply              write the registered cloud
  --engine lio|icp           lidar-inertial filter (default) or lidar-only ICP
  --compare                  run both engines and compare
  --imu-offset MS            shift IMU timestamps by MS milliseconds
  --sweep-imu-offset A:B:S   try IMU offsets from A to B ms in steps of S, report the sharpest
  --skip S                   ignore the first S seconds of the recording
  --duration S               process at most S seconds
  --max-range M              ignore returns beyond M metres (default 40)
  --tune key=value           filter tuning, e.g. --tune scan_voxel=0.15 (repeatable)";

struct Opts {
    file: PathBuf,
    ply: Option<PathBuf>,
    engine: String,
    compare: bool,
    imu_offset_ms: f64,
    sweep: Option<(f64, f64, f64)>,
    skip: f64,
    duration: f64,
    max_range: f32,
    tuning: LioTuning,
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
        engine: "lio".into(),
        compare: false,
        imu_offset_ms: 0.0,
        sweep: None,
        skip: 0.0,
        duration: f64::INFINITY,
        max_range: 40.0,
        tuning: LioTuning::default(),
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
            "--engine" => o.engine = val(),
            "--compare" => o.compare = true,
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
    /// Other packet types seen: (type, count).
    other: std::collections::BTreeMap<u32, usize>,
}

fn load(o: &Opts) -> std::io::Result<Data> {
    let records = lidar_kit::recording::read_recording(&o.file)?;
    let mut framer = PacketFramer::new();
    let mut data = Data { packets: Vec::new(), imu: Vec::new(), seconds: 0.0, other: Default::default() };
    for (t, bytes) in &records {
        if *t < o.skip || *t > o.skip + o.duration {
            continue;
        }
        data.seconds = t - o.skip;
        framer.reset();
        framer.feed_with(bytes, |p| match p {
            LidarPacket::Points(pp) => {
                let mut v = Vec::with_capacity(pp.point_count());
                pp.append_timed_points(&mut v, 0.0, 100.0);
                data.packets.push(v);
            }
            LidarPacket::Imu(imu) => data.imu.push((data.packets.len(), ImuSample::from(&imu))),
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
    let config = HandheldConfig {
        max_range: o.max_range,
        imu_time_offset: imu_offset_ms / 1000.0,
        use_imu: engine != "icp",
        ..Default::default()
    };
    let mut odometry = if engine == "icp" {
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

    if let Some((a, b, step)) = o.sweep {
        let mut best = (f32::INFINITY, 0.0);
        let mut ms = a;
        while ms <= b + 1e-9 {
            let out = run(&data, &o, "lio", ms);
            let m = report(&format!("IMU offset {ms:+.1} ms"), &out);
            if m < best.0 {
                best = (m, ms);
            }
            ms += step;
        }
        println!("Sharpest with IMU offset {:+.1} ms (median thickness {:.1} mm)", best.1, best.0 * 1e3);
        return;
    }

    let engines: Vec<&str> = if o.compare { vec!["icp", "lio"] } else { vec![o.engine.as_str()] };
    let mut last = None;
    for engine in engines {
        let name = if engine == "icp" { "lidar-only ICP" } else { "lidar-inertial filter" };
        let out = run(&data, &o, engine, o.imu_offset_ms);
        report(name, &out);
        last = Some(out);
    }
    if let (Some(path), Some(out)) = (&o.ply, last) {
        let points = out.odometry.output();
        let duration = Duration::from_secs_f64(data.seconds).as_secs_f64();
        match ply::write_points(points, SystemTime::now(), duration, path) {
            Ok(()) => println!("Wrote {} points to {}", points.len(), path.display()),
            Err(e) => {
                eprintln!("l2replay: cannot write {}: {e}", path.display());
                std::process::exit(1)
            }
        }
    }
}
