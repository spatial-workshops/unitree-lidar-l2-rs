//! Thread-safe sink for packets arriving from the receive thread.
//!
//! Keeps a rolling window of the most recent points for the live preview, collects every
//! point while a scan is running, and tracks statistics about the stream.

use crate::cloud::LidarPoint;
use crate::protocol::{LidarAckPacket, LidarImuPacket, LidarInsideState, LidarPacket, LidarVersionPacket};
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
                let pts = p.points_in_range(lo, hi);
                let mut g = self.inner.lock().unwrap();
                let g = &mut *g;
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
                    g.scan_points.extend_from_slice(&pts[..pts.len().min(room)]);
                }
            }
            LidarPacket::Imu(imu) => {
                let mut g = self.inner.lock().unwrap();
                g.stats.imu_packets += 1;
                g.stats.imu = Some(*imu);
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
    }

    pub fn scan_point_count(&self) -> usize {
        self.inner.lock().unwrap().scan_points.len()
    }

    pub fn is_scanning(&self) -> bool {
        self.inner.lock().unwrap().scanning
    }

    /// Stops collecting and hands over the collected points.
    pub fn end_scan(&self) -> Vec<LidarPoint> {
        let mut g = self.inner.lock().unwrap();
        g.scanning = false;
        std::mem::take(&mut g.scan_points)
    }

    pub fn reset(&self) {
        let mut g = self.inner.lock().unwrap();
        g.stats = CaptureStats::default();
        g.ring_write = 0;
        g.ring_count = 0;
        g.ring_revision += 1;
        g.scanning = false;
        g.scan_points = Vec::new();
    }
}
