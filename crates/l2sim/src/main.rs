//! `l2sim`: pretends to be a Unitree L2 on the local machine.
//!
//! Listens for commands on the lidar port (default 127.0.0.1:6101) and streams point and IMU
//! packets to the host port (default 127.0.0.1:6201) while the "motor" runs. Point the viewer
//! at lidar IP 127.0.0.1 to use it.

use lidar_kit::protocol::{packet_type, HEADER_MAGIC, HEADER_SIZE};
use lidar_kit::sim::{walking_pose, FakeLidar, SimNoise};
use lidar_kit::WorkMode;
use std::net::{SocketAddr, UdpSocket};
use std::time::{Duration, Instant};

struct Args {
    listen: SocketAddr,
    host: SocketAddr,
    handheld: bool,
    still: f64,
    rate: f64,
    replay: Option<std::path::PathBuf>,
    looped: bool,
    work_mode: u32,
    sideways: bool,
}

fn usage() -> ! {
    eprintln!(
        "usage: l2sim [--listen 127.0.0.1:6101] [--host 127.0.0.1:6201] [--handheld] [--still SECONDS] [--rate PACKETS_PER_SEC]\n\
         \n\
         --handheld   walk the virtual sensor around the room (after --still seconds, default 3)\n\
         --replay F   stream a raw recording (.l2raw) instead of simulating; --loop repeats it\n\
         --rate       point packets per second (default 216, like the real L2)\n\
         --sideways   lidar on its side, cable up (its −X axis up), as some handheld rigs and robots mount it\n\
         --work-mode N  starting work mode bits (default 0); 4 = IMU off, 16 = standby on power-up"
    );
    std::process::exit(2)
}

fn parse_args() -> Args {
    let mut a = Args {
        listen: "127.0.0.1:6101".parse().unwrap(),
        host: "127.0.0.1:6201".parse().unwrap(),
        handheld: false,
        still: 3.0,
        rate: 216.0,
        replay: None,
        looped: false,
        work_mode: 0,
        sideways: false,
    };
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        let mut val = || it.next().unwrap_or_else(|| usage());
        match arg.as_str() {
            "--listen" => a.listen = val().parse().unwrap_or_else(|_| usage()),
            "--host" => a.host = val().parse().unwrap_or_else(|_| usage()),
            "--handheld" => a.handheld = true,
            "--still" => a.still = val().parse().unwrap_or_else(|_| usage()),
            "--rate" => a.rate = val().parse().unwrap_or_else(|_| usage()),
            "--replay" => a.replay = Some(val().into()),
            "--loop" => a.looped = true,
            "--sideways" => a.sideways = true,
            "--work-mode" => a.work_mode = val().parse().unwrap_or_else(|_| usage()),
            _ => usage(),
        }
    }
    a
}

fn main() -> std::io::Result<()> {
    let args = parse_args();
    let socket = UdpSocket::bind(args.listen)?;
    socket.set_read_timeout(Some(Duration::from_millis(1)))?;
    if let Some(path) = &args.replay {
        return replay(&socket, &args, path);
    }
    eprintln!(
        "l2sim: listening on {}, streaming to {} ({} mode)",
        args.listen,
        args.host,
        if args.handheld { "handheld" } else { "static" }
    );

    let mut lidar = FakeLidar::new(0x5EED);
    lidar.clock_offset = 1_000.0;
    // L2-like range noise and a realistic IMU (noise, biases, off-centre mounting).
    lidar.noise = SimNoise::default();
    let start = Instant::now();
    // Work mode as stored on the "lidar"; a new one takes effect at the next reset.
    let mut mode = WorkMode(args.work_mode);
    let mut pending_mode = mode;
    eprintln!("l2sim: work mode {} ({})", mode.0, mode.describe());
    // The real L2 spins on power-up unless its work mode says standby.
    let mut motor_since: Option<f64> = mode.spin_on_power_up().then_some(0.0);
    let packet_dt = 1.0 / args.rate;
    let mut next_points = 0.0f64;
    let mut next_imu = 0.0f64;
    let mut buf = [0u8; 2048];
    let mut sent = 0u64;
    let mut last_report = 0.0;

    loop {
        // Commands from the host.
        match socket.recv_from(&mut buf) {
            Ok((n, from)) => {
                if let Some((ptype, cmd, value)) = parse_command(&buf[..n]) {
                    if ptype == packet_type::WORK_MODE_CONFIG {
                        pending_mode = WorkMode(cmd);
                        eprintln!("l2sim: work mode {} stored ({}), applies after reset", cmd, pending_mode.describe());
                    }
                    if ptype == packet_type::USER_COMMAND {
                        let now = start.elapsed().as_secs_f64();
                        match (cmd, value) {
                            (2, 0) => {
                                eprintln!("l2sim: start rotation");
                                motor_since.get_or_insert(now);
                            }
                            (2, _) => {
                                eprintln!("l2sim: standby");
                                motor_since = None;
                            }
                            (3, _) => {
                                socket.send_to(&lidar.version_packet(), from)?;
                            }
                            (1, _) => {
                                // Reboot: silent for 2 s, then start in the stored mode.
                                mode = pending_mode;
                                eprintln!("l2sim: reset, restarting in work mode {} ({})", mode.0, mode.describe());
                                motor_since = mode.spin_on_power_up().then_some(now + 2.0);
                            }
                            _ => {}
                        }
                        socket.send_to(&FakeLidar::ack_packet(cmd, value), from)?;
                    }
                }
            }
            Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
            Err(e) => eprintln!("l2sim: receive error: {e}"),
        }

        let now = start.elapsed().as_secs_f64();
        let Some(since) = motor_since.filter(|&s| s <= now) else {
            next_points = now;
            next_imu = now;
            continue;
        };
        let (handheld, still, sideways) = (args.handheld, args.still, args.sideways);
        let pose = move |t: f64| {
            let p = if handheld { walking_pose(t - since, still) } else { walking_pose(0.0, f64::INFINITY) };
            if sideways {
                lidar_kit::odometry::Pose::new(
                    p.rotation * glam::Quat::from_rotation_y(std::f32::consts::FRAC_PI_2),
                    p.translation,
                )
            } else {
                p
            }
        };

        while next_imu <= now {
            if mode.imu() {
                let pkt = lidar.imu_packet(next_imu, pose);
                let _ = socket.send_to(&pkt, args.host);
            }
            next_imu += 1.0 / 1000.0; // the L2 samples its IMU at 1 kHz
        }
        while next_points <= now {
            let pkt = lidar.point_packet(next_points, packet_dt, pose);
            let _ = socket.send_to(&pkt, args.host);
            next_points += packet_dt;
            sent += 1;
        }
        if now - last_report >= 5.0 {
            eprintln!("l2sim: {sent} point packets sent");
            last_report = now;
        }
    }
}

/// Streams a recording at its original pace, acknowledging commands.
fn replay(socket: &UdpSocket, args: &Args, path: &std::path::Path) -> std::io::Result<()> {
    let records = lidar_kit::recording::read_recording(path)?;
    let duration = records.last().map_or(0.0, |r| r.0);
    eprintln!("l2sim: replaying {} ({} datagrams, {duration:.0} s) to {}", path.display(), records.len(), args.host);
    let mut buf = [0u8; 2048];
    loop {
        let start = Instant::now();
        for (t, data) in &records {
            // Answer commands while waiting for the next datagram's time.
            loop {
                let wait = *t - start.elapsed().as_secs_f64();
                if wait <= 0.0 {
                    break;
                }
                if let Ok((n, from)) = socket.recv_from(&mut buf) {
                    if let Some((packet_type::USER_COMMAND, cmd, value)) = parse_command(&buf[..n]) {
                        socket.send_to(&FakeLidar::ack_packet(cmd, value), from)?;
                    }
                }
            }
            let _ = socket.send_to(data, args.host);
        }
        if !args.looped {
            eprintln!("l2sim: replay finished");
            return Ok(());
        }
    }
}

/// (packet type, command type, value) of a framed user command.
fn parse_command(b: &[u8]) -> Option<(u32, u32, u32)> {
    if b.len() < HEADER_SIZE + 8 || b[..4] != HEADER_MAGIC {
        return None;
    }
    let u = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
    Some((u(4), u(HEADER_SIZE), u(HEADER_SIZE + 4)))
}
