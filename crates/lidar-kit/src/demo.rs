//! A synthetic "room" point cloud roughly like what an L2 sitting on a desk would see, so the
//! viewer can be tried without hardware.

use crate::cloud::{LidarPoint, PointCloud, Viewpoints};
use glam::Vec3;
use std::f32::consts::PI;

pub fn make_room(point_count: usize, seed: u64) -> PointCloud {
    let mut rng = SplitMix64::new(seed);
    let mut r = move |lo: f32, hi: f32| lo + (hi - lo) * rng.next_unit() as f32;

    // Room is 8 x 6 x 3 m, lidar at origin, 0.8 m above the floor.
    let (x_min, x_max, y_min, y_max) = (-3.0f32, 5.0f32, -3.0f32, 3.0f32);
    let (floor_z, ceil_z) = (-0.8f32, 2.2f32);

    let mut pts = Vec::with_capacity(point_count);
    for _ in 0..point_count {
        let pick = r(0.0, 1.0);
        let mut reflect = r(20.0, 80.0);
        let p = if pick < 0.25 {
            Vec3::new(r(x_min, x_max), r(y_min, y_max), floor_z + r(-0.01, 0.01))
        } else if pick < 0.40 {
            Vec3::new(r(x_min, x_max), r(y_min, y_max), ceil_z + r(-0.01, 0.01))
        } else if pick < 0.52 {
            Vec3::new(x_max + r(-0.01, 0.01), r(y_min, y_max), r(floor_z, ceil_z))
        } else if pick < 0.62 {
            Vec3::new(x_min + r(-0.01, 0.01), r(y_min, y_max), r(floor_z, ceil_z))
        } else if pick < 0.74 {
            Vec3::new(r(x_min, x_max), y_max + r(-0.01, 0.01), r(floor_z, ceil_z))
        } else if pick < 0.84 {
            Vec3::new(r(x_min, x_max), y_min + r(-0.01, 0.01), r(floor_z, ceil_z))
        } else if pick < 0.92 {
            // A table: top plus legs.
            if r(0.0, 1.0) < 0.7 {
                Vec3::new(r(1.5, 3.0), r(-1.0, 0.0), -0.05 + r(-0.01, 0.01))
            } else {
                let lx = if r(0.0, 1.0) < 0.5 { 1.55 } else { 2.95 };
                let ly = if r(0.0, 1.0) < 0.5 { -0.95 } else { -0.05 };
                Vec3::new(lx + r(-0.01, 0.01), ly + r(-0.01, 0.01), r(floor_z, -0.05))
            }
        } else {
            // A pillar / person-sized cylinder.
            let a = r(0.0, 2.0 * PI);
            reflect = r(120.0, 220.0);
            Vec3::new(2.0 + 0.25 * a.cos(), 1.6 + 0.25 * a.sin(), r(floor_z, 1.0))
        };
        // The L2 sees a hemisphere-ish field of view; drop what's straight below it.
        if p.z < -0.3 && (p.x * p.x + p.y * p.y) < 0.4 {
            continue;
        }
        pts.push(LidarPoint::new(p.x, p.y, p.z, reflect));
    }
    PointCloud { viewpoints: Viewpoints::Fixed(Vec3::ZERO), ..PointCloud::new(pts) }
}

/// Small, fast, deterministic PRNG.
#[derive(Debug, Clone)]
pub struct SplitMix64 {
    state: u64,
}

impl SplitMix64 {
    pub fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in [0, 1).
    pub fn next_unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
}
