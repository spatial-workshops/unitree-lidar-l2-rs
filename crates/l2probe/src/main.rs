//! l2probe — command-line check that the Unitree L2 is reachable and streaming.
//!
//! ```text
//! l2probe                                   # listen 10 s with factory defaults
//! l2probe --seconds 30
//! l2probe --lidar-ip 192.168.1.62 --lidar-port 6101 --local-port 6201
//! l2probe --stop                            # put the motor in standby and exit
//! l2probe --start                           # spin the motor up and exit
//! l2probe --ply scan.ply                    # also save every point received to a PLY
//! l2probe --work-mode 0                     # restore the factory work mode (IMU on), reset
//! ```

use lidar_kit::{ply, CaptureBuffer, ConnectionConfig, LidarPacket, LidarUdpConnection, PointCloud, WorkMode};
use std::path::PathBuf;
use std::process::exit;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

const USAGE: &str = "usage: l2probe [--lidar-ip IP] [--lidar-port N] [--local-port N] [--bind IP]
               [--seconds S] [--ply FILE] [--start | --stop | --work-mode N]

  --work-mode N  write the lidar's work mode and reset it. Bits: 1 wide FOV (192°),
                 4 IMU off, 16 standby on power-up; 0 is the factory setting
                 (standard FOV, IMU on, spins up on power-up). The serial bit (8) is refused.";

fn main() {
    let mut config = ConnectionConfig::default();
    let mut seconds = 10.0f64;
    let mut command: Option<&str> = None;
    let mut ply_path: Option<PathBuf> = None;
    let mut work_mode: Option<u32> = None;

    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        let mut value = |flag: &str| {
            args.next().unwrap_or_else(|| {
                eprintln!("missing value for {flag}");
                exit(2)
            })
        };
        match arg.as_str() {
            "--lidar-ip" => config.lidar_ip = value(&arg),
            "--lidar-port" => config.lidar_port = value(&arg).parse().unwrap_or(config.lidar_port),
            "--local-port" => config.local_port = value(&arg).parse().unwrap_or(config.local_port),
            "--bind" => config.bind_address = value(&arg),
            "--seconds" => seconds = value(&arg).parse().unwrap_or(seconds),
            "--start" => command = Some("start"),
            "--stop" => command = Some("stop"),
            "--ply" => ply_path = Some(value(&arg).into()),
            "--work-mode" => {
                let v = value(&arg);
                work_mode = Some(v.parse().unwrap_or_else(|_| {
                    eprintln!("--work-mode needs a number, got {v}");
                    exit(2)
                }));
                command = Some("work-mode");
            }
            "-h" | "--help" => {
                println!("{USAGE}");
                exit(0);
            }
            other => {
                eprintln!("unknown argument {other}\n{USAGE}");
                exit(2);
            }
        }
    }

    println!(
        "L2 probe: lidar {}:{}, listening on {}:{}",
        config.lidar_ip, config.lidar_port, config.bind_address, config.local_port
    );

    let capture = Arc::new(CaptureBuffer::default());
    let connection = LidarUdpConnection::new(config.clone());
    let printed_first = Arc::new(AtomicBool::new(false));

    let (c1, c2, first) = (capture.clone(), capture.clone(), printed_first.clone());
    let started = connection.start(
        Arc::new(move |packet: LidarPacket| {
            c1.ingest(&packet);
            if let LidarPacket::Points(p) = &packet {
                if !first.swap(true, Ordering::SeqCst) {
                    let pts = p.points();
                    println!(
                        "First point packet: seq {}, {} samples, {} valid points",
                        p.info.seq,
                        p.point_count(),
                        pts.len()
                    );
                    for pt in pts.iter().take(5) {
                        println!("  ({:.3}, {:.3}, {:.3})  intensity {:.0}", pt.x, pt.y, pt.z, pt.intensity);
                    }
                }
            }
        }),
        Some(Arc::new(move |bytes: &[u8]| c2.note_datagram(bytes.len()))),
    );
    if let Err(e) = started {
        println!("error: {e}");
        exit(1);
    }

    match command {
        Some("start") => {
            connection.start_rotation();
            std::thread::sleep(Duration::from_millis(500));
            println!("Sent start-rotation command.");
            exit(0);
        }
        Some("stop") => {
            connection.stop_rotation();
            std::thread::sleep(Duration::from_millis(500));
            println!("Sent standby (stop rotation) command.");
            exit(0);
        }
        Some("work-mode") => {
            let mode = WorkMode(work_mode.unwrap_or(0));
            if mode.0 & WorkMode::SERIAL != 0 {
                eprintln!("refusing to set serial mode: the lidar would stop answering over Ethernet");
                exit(2);
            }
            println!("Setting work mode {} ({}) and resetting the lidar…", mode.0, mode.describe());
            connection.set_work_mode(mode);
            std::thread::sleep(Duration::from_millis(500));
            println!("Done. The lidar restarts; run l2probe again in a few seconds to check the data.");
            exit(0);
        }
        _ => {}
    }

    connection.start_rotation();
    connection.request_version();
    if ply_path.is_some() {
        capture.begin_scan();
    }

    let mut last = capture.snapshot_stats();
    let mut printed_version = false;
    for second in 1..=(seconds.ceil() as usize).max(1) {
        std::thread::sleep(Duration::from_secs(1));
        let s = capture.snapshot_stats();
        if !printed_version {
            if let Some(v) = &s.version {
                println!("Lidar firmware {}, hardware {} {}", v.software_string(), v.hardware_string(), v.name);
                printed_version = true;
            }
        }
        let mut line = format!(
            "[{second:3}s] datagrams {:5}  point pkts {:4}  imu pkts {:4}  points {:6}",
            s.datagrams - last.datagrams,
            s.point_packets - last.point_packets,
            s.imu_packets - last.imu_packets,
            s.points_received - last.points_received
        );
        if let Some(st) = &s.state {
            line += &format!("  APD {:.1}°C", st.apd_temperature);
        }
        println!("{line}");
        if s.datagrams == 0 && second == 3 {
            println!(
                "No data yet. Check:\n  \
                 • the lidar has 12 V power and is spinning\n  \
                 • this machine's Ethernet adapter has IP 192.168.1.2, mask 255.255.255.0\n  \
                 • nothing else (e.g. L2 Viewer) is already using UDP port {}\n  \
                 • the firewall / Local Network permission allows incoming UDP",
                config.local_port
            );
        }
        last = s;
    }

    if let Some(path) = ply_path {
        let points = capture.end_scan();
        let mut cloud = PointCloud::new(points);
        cloud.duration = seconds;
        match ply::write(&cloud, &path) {
            Ok(()) => println!("Wrote {} points to {}", cloud.len(), path.display()),
            Err(e) => println!("error writing PLY: {e}"),
        }
    }

    connection.stop();
    let total = capture.snapshot_stats();
    println!(
        "Done. {} point packets, {} IMU packets, {} points.",
        total.point_packets, total.imu_packets, total.points_received
    );
    if total.point_packets > 0 && total.imu_packets == 0 {
        println!(
            "Note: no IMU data. The lidar's work mode probably has the IMU switched off; handheld \
             scans then use lidar-only tracking. `l2probe --work-mode 0` restores the factory mode \
             (IMU on), or use Lidar Settings in the app."
        );
    }
    exit(if total.datagrams > 0 { 0 } else { 1 });
}
