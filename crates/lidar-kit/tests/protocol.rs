use lidar_kit::protocol::{self, make_packet};
use lidar_kit::{ply, LidarPacket, LidarPoint, PacketFramer, PointCloud};

/// Builds a 1044-byte point-data packet the way the lidar would.
fn make_point_packet(ranges: &[u16], angle_min: f32, angle_increment: f32, h_start: f32, h_step: f32) -> Vec<u8> {
    let mut payload = Vec::new();
    let u32 = |p: &mut Vec<u8>, v: u32| p.extend_from_slice(&v.to_le_bytes());
    let f32 = |p: &mut Vec<u8>, v: f32| p.extend_from_slice(&v.to_le_bytes());
    // DataInfo
    for v in [7, 1020, 1_700_000_000, 0] {
        u32(&mut payload, v);
    }
    // LidarInsideState
    u32(&mut payload, 0);
    u32(&mut payload, 0);
    for v in [0.0, 0.0, 0.0, 40.0, 0.0, 0.0, 35.0] {
        f32(&mut payload, v);
    }
    // LidarCalibParam: a, b, theta bias, alpha bias, beta, xi, range bias, range scale
    for v in [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.001] {
        f32(&mut payload, v);
    }
    // Line info
    for v in [h_start, h_step, 0.1, 0.05, 100.0, angle_min, angle_increment, 1e-5] {
        f32(&mut payload, v);
    }
    u32(&mut payload, ranges.len() as u32);
    for i in 0..300 {
        let r = ranges.get(i).copied().unwrap_or(0);
        payload.extend_from_slice(&r.to_le_bytes());
    }
    for i in 0..300 {
        payload.push(if i < ranges.len() { 10 + i as u8 } else { 0 });
    }
    assert_eq!(payload.len(), 1020);
    make_packet(102, &payload)
}

#[test]
fn crc32_matches_standard_check_value() {
    assert_eq!(protocol::crc32(b"123456789"), 0xCBF4_3926);
    assert_eq!(protocol::crc32(&[]), 0);
}

#[test]
fn start_rotation_packet_layout() {
    let bytes = protocol::start_rotation_packet();
    assert_eq!(bytes.len(), 32);
    assert_eq!(bytes[0..4], [0x55, 0xAA, 0x05, 0x0A]);
    assert_eq!(bytes[4..8], [100, 0, 0, 0]); // user command packet
    assert_eq!(bytes[8..12], [32, 0, 0, 0]); // total size
    assert_eq!(bytes[12..20], [2, 0, 0, 0, 0, 0, 0, 0]); // standby, value 0 = start
    let crc = protocol::crc32(&bytes[12..20]);
    assert_eq!(bytes[20..24], crc.to_le_bytes());
    assert_eq!(bytes[30..32], [0x00, 0xFF]);
}

#[test]
fn work_mode_packet_layout() {
    // 28 bytes as in Unitree's LidarWorkModeConfigPacket; 4 = IMU off.
    let mode = protocol::WorkMode::new(false, false, true);
    assert_eq!(mode.0, 4);
    assert!(!mode.imu() && mode.spin_on_power_up() && !mode.wide_fov());
    assert_eq!(protocol::WorkMode::default().0, 0);
    assert_eq!(protocol::WorkMode::new(true, true, false).0, 1 | 16);
    let bytes = protocol::work_mode_packet(mode);
    assert_eq!(bytes.len(), 28);
    assert_eq!(bytes[4..8], [107, 0, 0, 0]);
    assert_eq!(bytes[8..12], [28, 0, 0, 0]);
    assert_eq!(bytes[12..16], [4, 0, 0, 0]);
    assert_eq!(bytes[16..20], protocol::crc32(&bytes[12..16]).to_le_bytes());
}

#[test]
fn framer_decodes_command_packet_and_skips_garbage() {
    let mut framer = PacketFramer::new();
    let mut data = vec![1, 2, 3, 0x55, 0xAA];
    let packet = protocol::stop_rotation_packet();
    data.extend_from_slice(&packet);
    data.extend_from_slice(&packet);
    let out = framer.feed(&data);
    assert_eq!(out.len(), 2);
    assert_eq!(out[0], LidarPacket::Other { packet_type: 100, size: 32 });
}

#[test]
fn framer_handles_split_packets() {
    let mut framer = PacketFramer::new();
    let packet = make_point_packet(&[1000], 0.0, 0.01, 0.0, 0.0);
    assert!(framer.feed(&packet[..500]).is_empty());
    assert_eq!(framer.feed(&packet[500..]).len(), 1);
}

#[test]
fn framer_rejects_corrupted_packet() {
    let mut framer = PacketFramer::new();
    let mut packet = make_point_packet(&[1000], 0.0, 0.01, 0.0, 0.0);
    packet[200] ^= 0xFF;
    assert!(framer.feed(&packet).is_empty());
    assert_eq!(framer.crc_errors, 1);
}

#[test]
fn point_conversion_with_ideal_calibration() {
    // With zero offsets/angles: x = -sin(theta)*cos(alpha)*r, y = cos(theta)*cos(alpha)*r,
    // z = sin(alpha)*r.
    let packet = make_point_packet(&[2000, 0, 3000], 0.0, std::f32::consts::FRAC_PI_2, 0.0, 0.0);
    let decoded = PacketFramer::new().feed(&packet);
    let Some(LidarPacket::Points(p)) = decoded.first() else { panic!("expected points") };
    assert_eq!(p.point_count(), 3);
    assert_eq!(p.ranges, [2000, 0, 3000]);
    assert_eq!(p.intensities, [10, 11, 12]);

    let pts = p.points();
    assert_eq!(pts.len(), 2); // the zero range is skipped
    assert!((pts[0].x - 0.0).abs() < 1e-5);
    assert!((pts[0].y - 2.0).abs() < 1e-5);
    assert!((pts[0].z - 0.0).abs() < 1e-5);
    assert_eq!(pts[0].intensity, 10.0);
    // Third sample: alpha = pi -> pointing backwards (-y).
    assert!((pts[1].y + 3.0).abs() < 1e-4);
    assert!(pts[1].z.abs() < 1e-4);
}

#[test]
fn imu_and_version_packets_decode() {
    let mut payload = vec![0u8; 56];
    payload[44..48].copy_from_slice(&9.81f32.to_le_bytes()); // accel.x... index 44 = accel x
    let packet = make_packet(104, &payload);
    let out = PacketFramer::new().feed(&packet);
    let Some(LidarPacket::Imu(imu)) = out.first() else { panic!("expected imu") };
    assert_eq!(imu.linear_acceleration[0], 9.81);

    let mut payload = vec![0u8; 80];
    payload[..8].copy_from_slice(&[1, 2, 0, 0, 2, 0, 5, 1]);
    payload[8..10].copy_from_slice(b"L2");
    let packet = make_packet(105, &payload);
    let out = PacketFramer::new().feed(&packet);
    let Some(LidarPacket::Version(v)) = out.first() else { panic!("expected version") };
    assert_eq!(v.software_string(), "2.0.5.1");
    assert_eq!(v.name, "L2");
}

fn temp_path(name: &str) -> std::path::PathBuf {
    std::env::temp_dir().join(format!("l2-test-{}-{name}", std::process::id()))
}

#[test]
fn ply_round_trip() {
    let cloud = PointCloud::new(vec![LidarPoint::new(1.0, 2.0, 3.0, 4.0), LidarPoint::new(-1.0, -2.5, 0.25, 255.0)]);
    let path = temp_path("roundtrip.ply");
    ply::write(&cloud, &path).unwrap();
    let read = ply::read(&path).unwrap();
    let _ = std::fs::remove_file(&path);
    assert_eq!(read.points, cloud.points);
}

#[test]
fn ply_reads_ascii() {
    let text = "ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\nend_header\n1 2 3\n4 5 6\n";
    let read = ply::read_bytes(text.as_bytes()).unwrap();
    let pos: Vec<[f32; 3]> = read.points.iter().map(|p| [p.x, p.y, p.z]).collect();
    assert_eq!(pos, [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]);
}

#[test]
fn ply_reads_binary_with_doubles_and_extra_properties() {
    let mut data = b"ply\nformat binary_little_endian 1.0\nelement vertex 1\nproperty double x\nproperty double y\nproperty double z\nproperty uchar red\nproperty float scalar_intensity\nend_header\n".to_vec();
    for v in [1.5f64, -2.0, 3.25] {
        data.extend_from_slice(&v.to_le_bytes());
    }
    data.push(200);
    data.extend_from_slice(&77.0f32.to_le_bytes());
    let read = ply::read_bytes(&data).unwrap();
    assert_eq!(read.points, [LidarPoint::new(1.5, -2.0, 3.25, 77.0)]);
}

#[test]
fn ply_rejects_truncated_and_non_ply() {
    assert!(ply::read_bytes(b"hello").is_err());
    let data = b"ply\nformat binary_little_endian 1.0\nelement vertex 10\nproperty float x\nproperty float y\nproperty float z\nend_header\n\0\0\0\0";
    assert!(matches!(ply::read_bytes(data), Err(ply::PlyError::Truncated)));
}
