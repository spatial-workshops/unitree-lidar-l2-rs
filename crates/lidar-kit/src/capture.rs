//! Thread-safe sink for packets arriving from the receive thread.
//!
//! Keeps a rolling window of the most recent points for the live preview, collects every
//! point while a scan is running, and tracks statistics about the stream.
//!
//! With levelling on, points are rotated so that gravity (measured by the lidar's IMU) points
//! along −Z, whichever way the lidar is mounted or held: the floor becomes the XY plane. The
//! live preview uses a running gravity estimate; a static scan is levelled when it ends,
//! from the mean gravity over the scan.

use crate::cloud::LidarPoint;
use crate::odometry::rotation_between;
use crate::protocol::{LidarAckPacket, LidarImuPacket, LidarInsideState, LidarPacket, LidarVersionPacket};
use glam::{Quat, Vec3};
use std::sync::{Arc, Mutex};
use std::time::Instant;

#[derive(Debug, Clone, Default)]
pub struct CaptureStats {
    pub datagrams: usize,
    pub bytes: usize,
    pub point_packets: usize,
    pub imu_packets: usize,
    pub other_packets: usize,
    pub points_received: usize,
    pub last_packet_at: Option<Instant>,
    pub version: Option<LidarVersionPacket>,
    pub state: Option<LidarInsideState>,
    pub imu: Option<LidarImuPacket>,
    pub last_ack: Option<LidarAckPacket>,
}

/// Extra consumer for every packet (e.g. a `HandheldMapper` while a handheld scan runs).
pub type PacketTap = Arc<dyn Fn(&LidarPacket) + Send + Sync>;

struct Inner {
    stats: CaptureStats,
    ring: Vec<LidarPoint>,
    ring_write: usize,
    ring_count: usize,
    ring_revision: u64,
    scanning: bool,
    scan_points: Vec<LidarPoint>,
    range_min: f32,
    range_max: f32,
    tap: Option<PacketTap>,
    level: bool,
    /// Low-passed accelerometer reading (any units; only its direction is used).
    gravity: Option<Vec3>,
    gravity_samples: usize,
    last_imu_time: Option<f64>,
    /// Sum of accelerometer readings while a scan runs.
    scan_gravity: Vec3,
    scan_gravity_samples: usize,
}

/// Time constant of the live gravity estimate (s): long enough to average out the motor
/// vibration the L2's IMU picks up, short enough to follow the sensor being turned.
const GRAVITY_TIME_CONSTANT: f64 = 0.5;
/// IMU samples needed before levelling starts.
const MIN_GRAVITY_SAMPLES: usize = 50;

/// Rotation that takes `gravity_up` (the accelerometer's reading at rest, which points up) to +Z.
fn levelling(gravity_up: Vec3) -> Option<Quat> {
    (gravity_up.length_squared() > 1e-6).then(|| rotation_between(gravity_up.normalize(), Vec3::Z))
}

pub struct CaptureBuffer {
    inner: Mutex<Inner>,
    live_capacity: usize,
    max_scan_points: usize,
}

impl Default for CaptureBuffer {
    fn default() -> Self {
        Self::new(200_000, 30_000_000)
    }
}

impl CaptureBuffer {
    pub fn new(live_capacity: usize, max_scan_points: usize) -> Self {
        Self {
            inner: Mutex::new(Inner {
                stats: CaptureStats::default(),
                ring: vec![LidarPoint::default(); live_capacity],
                ring_write: 0,
                ring_count: 0,
                ring_revision: 0,
                scanning: false,
                scan_points: Vec::new(),
                range_min: 0.05,
                range_max: 100.0,
                tap: None,
                level: true,
                gravity: None,
                gravity_samples: 0,
                last_imu_time: None,
                scan_gravity: Vec3::ZERO,
                scan_gravity_samples: 0,
            }),
            live_capacity,
            max_scan_points,
        }
    }

    /// Size of the live window, in points.
    pub fn live_capacity(&self) -> usize {
        self.live_capacity
    }

    /// Points closer than `min` or farther than `max` (metres) are discarded.
    pub fn set_range_limits(&self, min: f32, max: f32) {
        let mut g = self.inner.lock().unwrap();
        g.range_min = min;
        g.range_max = max;
    }

    // --- Producer side (receive thread) ---

    pub fn note_datagram(&self, bytes: usize) {
        let mut g = self.inner.lock().unwrap();
        g.stats.datagrams += 1;
        g.stats.bytes += bytes;
        g.stats.last_packet_at = Some(Instant::now());
    }

    /// Level points with gravity from the IMU (on by default). Without IMU data, points stay
    /// in the lidar's own frame.
    pub fn set_levelling(&self, on: bool) {
        self.inner.lock().unwrap().level = on;
    }

    /// The rotation currently applied to live points (identity when not levelling).
    pub fn live_levelling(&self) -> Option<Quat> {
        let g = self.inner.lock().unwrap();
        g.live_rotation()
    }

    pub fn set_tap(&self, tap: Option<PacketTap>) {
        self.inner.lock().unwrap().tap = tap;
    }

    pub fn ingest(&self, packet: &LidarPacket) {
        let tap = self.inner.lock().unwrap().tap.clone();
        if let Some(tap) = tap {
            tap(packet);
        }
        match packet {
            LidarPacket::Points(p) => {
                // Do the trigonometry outside the lock.
                let (lo, hi) = {
                    let g = self.inner.lock().unwrap();
                    (g.range_min, g.range_max)
                };
                let mut pts = p.points_in_range(lo, hi);
                let mut g = self.inner.lock().unwrap();
                let g = &mut *g;
                // Scan points stay raw until the scan ends; the live window is levelled now.
                let raw_for_scan = (g.scanning && g.level).then(|| pts.clone());
                if let Some(r) = g.live_rotation() {
                    rotate(&mut pts, r);
                }
                g.stats.point_packets += 1;
                g.stats.points_received += pts.len();
                g.stats.state = Some(p.state);
                g.stats.last_packet_at = Some(Instant::now());
                let cap = g.ring.len();
                if cap > 0 {
                    for &point in &pts {
                        g.ring[g.ring_write] = point;
                        g.ring_write = (g.ring_write + 1) % cap;
                    }
                    g.ring_count = (g.ring_count + pts.len()).min(cap);
                }
                g.ring_revision += 1;
                if g.scanning && g.scan_points.len() < self.max_scan_points {
                    let room = self.max_scan_points - g.scan_points.len();
                    let src = raw_for_scan.as_deref().unwrap_or(&pts);
                    g.scan_points.extend_from_slice(&src[..src.len().min(room)]);
                }
            }
            LidarPacket::Imu(imu) => {
                let mut g = self.inner.lock().unwrap();
                g.stats.imu_packets += 1;
                g.stats.imu = Some(*imu);
                let a = Vec3::from_array(imu.linear_acceleration);
                if a.is_finite() && a.length_squared() > 1e-6 {
                    let t = imu.info.timestamp();
                    let dt = g.last_imu_time.map_or(0.004, |last| (t - last).clamp(0.0, 0.1));
                    g.last_imu_time = Some(t);
                    let alpha = (dt / GRAVITY_TIME_CONSTANT).min(1.0) as f32;
                    g.gravity = Some(match g.gravity {
                        Some(prev) => prev + (a - prev) * alpha,
                        None => a,
                    });
                    g.gravity_samples += 1;
                    if g.scanning {
                        g.scan_gravity += a;
                        g.scan_gravity_samples += 1;
                    }
                }
                g.stats.last_packet_at = Some(Instant::now());
            }
            LidarPacket::Version(v) => {
                let mut g = self.inner.lock().unwrap();
                g.stats.version = Some(v.clone());
                g.stats.other_packets += 1;
            }
            LidarPacket::Ack(a) => {
                let mut g = self.inner.lock().unwrap();
                g.stats.last_ack = Some(*a);
                g.stats.other_packets += 1;
            }
            LidarPacket::Other { .. } => {
                self.inner.lock().unwrap().stats.other_packets += 1;
            }
        }
    }

    // --- Consumer side ---

    pub fn snapshot_stats(&self) -> CaptureStats {
        self.inner.lock().unwrap().stats.clone()
    }

    /// Changes whenever new live points arrive (cheap to poll).
    pub fn live_revision(&self) -> u64 {
        self.inner.lock().unwrap().ring_revision
    }

    pub fn live_count(&self) -> usize {
        self.inner.lock().unwrap().ring_count
    }

    /// Copies the live window into `out` (cleared first) and returns its revision.
    pub fn copy_live(&self, out: &mut Vec<LidarPoint>) -> u64 {
        let g = self.inner.lock().unwrap();
        out.clear();
        out.extend_from_slice(&g.ring[..g.ring_count]);
        g.ring_revision
    }

    /// Returns the live window if it changed since `revision`.
    pub fn live_snapshot(&self, if_newer_than: u64) -> Option<(Vec<LidarPoint>, u64)> {
        let g = self.inner.lock().unwrap();
        if g.ring_revision == if_newer_than {
            return None;
        }
        Some((g.ring[..g.ring_count].to_vec(), g.ring_revision))
    }

    pub fn clear_live(&self) {
        let mut g = self.inner.lock().unwrap();
        g.ring_write = 0;
        g.ring_count = 0;
        g.ring_revision += 1;
    }

    pub fn begin_scan(&self) {
        let mut g = self.inner.lock().unwrap();
        g.scan_points = Vec::with_capacity(2_000_000);
        g.scanning = true;
        g.scan_gravity = Vec3::ZERO;
        g.scan_gravity_samples = 0;
    }

    pub fn scan_point_count(&self) -> usize {
        self.inner.lock().unwrap().scan_points.len()
    }

    pub fn is_scanning(&self) -> bool {
        self.inner.lock().unwrap().scanning
    }

    /// Stops collecting and hands over the collected points.
    /// With levelling on, the points are rotated using the mean gravity measured during the
    /// scan (the lidar is still for a static scan, so this is the most accurate estimate).
    pub fn end_scan(&self) -> Vec<LidarPoint> {
        let mut g = self.inner.lock().unwrap();
        g.scanning = false;
        let mut points = std::mem::take(&mut g.scan_points);
        let rotation = if !g.level {
            None
        } else if g.scan_gravity_samples >= MIN_GRAVITY_SAMPLES {
            levelling(g.scan_gravity / g.scan_gravity_samples as f32)
        } else {
            g.live_rotation()
        };
        drop(g);
        if let Some(r) = rotation {
            rotate(&mut points, r);
        }
        points
    }

    pub fn reset(&self) {
        let mut g = self.inner.lock().unwrap();
        g.stats = CaptureStats::default();
        g.ring_write = 0;
        g.ring_count = 0;
        g.ring_revision += 1;
        g.scanning = false;
        g.scan_points = Vec::new();
        g.gravity = None;
        g.gravity_samples = 0;
        g.last_imu_time = None;
    }
}

impl Inner {
    fn live_rotation(&self) -> Option<Quat> {
        if !self.level || self.gravity_samples < MIN_GRAVITY_SAMPLES {
            return None;
        }
        self.gravity.and_then(levelling)
    }
}

fn rotate(points: &mut [LidarPoint], r: Quat) {
    for p in points {
        let v = r * Vec3::new(p.x, p.y, p.z);
        (p.x, p.y, p.z) = (v.x, v.y, v.z);
    }
}
