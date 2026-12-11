//! Runs [`HandheldOdometry`] live: packets are handed over from the receive thread, frames
//! are processed on a private worker thread, and the UI polls snapshots.

use super::handheld::{HandheldConfig, HandheldOdometry, HandheldStatus};
use super::pose::{ImuSample, TimedPoint};
use crate::cloud::{LidarPoint, PointCloud, Viewpoints};
use crate::protocol::LidarPacket;
use glam::Vec3;
use std::sync::mpsc;
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant, SystemTime};

#[derive(Debug, Clone, Default)]
pub struct MapperSnapshot {
    pub status: HandheldStatus,
    pub trajectory: Vec<Vec3>,
}

#[derive(Debug, Clone)]
pub struct MapperResult {
    pub cloud: PointCloud,
    pub trajectory: Vec<Vec3>,
    pub status: HandheldStatus,
}

struct Shared {
    inbox_points: Vec<TimedPoint>,
    inbox_imu: Vec<ImuSample>,
    finished: bool,
    published: MapperSnapshot,
    // Decimated copy of the registered cloud, rebuilt on the worker (never on the UI thread).
    preview: Arc<Vec<LidarPoint>>,
    preview_revision: u64,
}

struct Inner {
    state: Mutex<Shared>,
    wake: Condvar,
}

pub struct HandheldMapper {
    inner: Arc<Inner>,
    result: Mutex<Option<mpsc::Receiver<MapperResult>>>,
}

/// Most points the live preview carries; more than this only costs upload bandwidth.
pub const MAX_PREVIEW_POINTS: usize = 1_500_000;
const PREVIEW_INTERVAL: Duration = Duration::from_millis(500);

impl HandheldMapper {
    pub fn new(config: HandheldConfig) -> Self {
        let inner = Arc::new(Inner {
            state: Mutex::new(Shared {
                inbox_points: Vec::new(),
                inbox_imu: Vec::new(),
                finished: false,
                published: MapperSnapshot::default(),
                preview: Arc::new(Vec::new()),
                preview_revision: 0,
            }),
            wake: Condvar::new(),
        });
        let (tx, rx) = mpsc::channel();
        let worker_inner = inner.clone();
        std::thread::Builder::new()
            .name("L2 handheld mapper".into())
            .spawn(move || worker(worker_inner, HandheldOdometry::new(config), tx))
            .expect("spawn mapper thread");
        Self { inner, result: Mutex::new(Some(rx)) }
    }

    /// Call from any thread (typically the UDP receive thread).
    pub fn ingest(&self, packet: &LidarPacket) {
        match packet {
            LidarPacket::Points(p) => {
                let mut pts = Vec::with_capacity(p.point_count());
                p.append_timed_points(&mut pts, 0.0, 100.0);
                let mut s = self.inner.state.lock().unwrap();
                if s.finished {
                    return;
                }
                s.inbox_points.extend_from_slice(&pts);
                drop(s);
                self.inner.wake.notify_one();
            }
            LidarPacket::Imu(imu) => {
                let mut s = self.inner.state.lock().unwrap();
                if !s.finished {
                    s.inbox_imu.push(ImuSample::from(imu));
                }
            }
            _ => {}
        }
    }

    pub fn snapshot(&self) -> MapperSnapshot {
        self.inner.state.lock().unwrap().published.clone()
    }

    /// The latest decimated preview of the registered cloud, if newer than `revision`.
    /// Never blocks on frame processing.
    pub fn preview(&self, if_newer_than: u64) -> Option<(Arc<Vec<LidarPoint>>, u64)> {
        let s = self.inner.state.lock().unwrap();
        (s.preview_revision != if_newer_than).then(|| (s.preview.clone(), s.preview_revision))
    }

    /// Stops accepting data; the worker processes what is left. Poll the returned receiver
    /// for the result.
    pub fn finish(&self) -> mpsc::Receiver<MapperResult> {
        self.inner.state.lock().unwrap().finished = true;
        self.inner.wake.notify_one();
        self.result.lock().unwrap().take().expect("finish called once")
    }
}

impl Drop for HandheldMapper {
    fn drop(&mut self) {
        // Make sure the worker exits even if `finish` was never called.
        self.inner.state.lock().unwrap().finished = true;
        self.inner.wake.notify_one();
    }
}

fn worker(inner: Arc<Inner>, mut odometry: HandheldOdometry, tx: mpsc::Sender<MapperResult>) {
    let started_at = SystemTime::now();
    let started = Instant::now();
    let mut last_preview = Instant::now() - PREVIEW_INTERVAL;
    loop {
        let (points, imu, finished) = {
            let mut s = inner.state.lock().unwrap();
            while s.inbox_points.is_empty() && !s.finished {
                s = inner.wake.wait(s).unwrap();
            }
            (std::mem::take(&mut s.inbox_points), std::mem::take(&mut s.inbox_imu), s.finished)
        };
        // IMU first so the gyro covers the new points' time span.
        for sample in &imu {
            odometry.add_imu(sample);
        }
        odometry.add_points(&points);

        if finished {
            odometry.flush();
            let duration = started.elapsed().as_secs_f64();
            let out = odometry.into_parts();
            let viewpoints =
                Viewpoints::PerFrame { positions: out.trajectory.clone(), frame_of_point: out.point_frames };
            let _ = tx.send(MapperResult {
                cloud: PointCloud { points: out.points, captured_at: started_at, duration, viewpoints },
                trajectory: out.trajectory,
                status: out.status,
            });
            return;
        }

        odometry.process();
        let snap = MapperSnapshot { status: odometry.status().clone(), trajectory: odometry.trajectory().to_vec() };
        let preview = (last_preview.elapsed() >= PREVIEW_INTERVAL).then(|| {
            last_preview = Instant::now();
            Arc::new(decimated(odometry.output(), MAX_PREVIEW_POINTS))
        });
        let mut s = inner.state.lock().unwrap();
        s.published = snap;
        if let Some(p) = preview {
            s.preview = p;
            s.preview_revision += 1;
        }
    }
}

fn decimated(all: &[LidarPoint], max_points: usize) -> Vec<LidarPoint> {
    if all.len() <= max_points || max_points == 0 {
        return all.to_vec();
    }
    let step = all.len() as f64 / max_points as f64;
    (0..max_points).map(|i| all[(i as f64 * step) as usize]).collect()
}
