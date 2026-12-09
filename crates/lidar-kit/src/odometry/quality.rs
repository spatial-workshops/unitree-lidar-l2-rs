//! Ground-truth-free sharpness metric for registered clouds: how thick do flat surfaces look?
//!
//! The cloud is cut into cubes; in every cube that holds a clearly planar patch (walls,
//! floors, table tops) the RMS distance of the points from their best-fit plane is measured.
//! A perfect trajectory leaves only the lidar's range noise; pose errors, drift and bad
//! deskewing make surfaces thicker.

use super::linalg::sym_eigen3;
use crate::cloud::LidarPoint;
use glam::{DVec3, IVec3};
use rustc_hash::FxHashMap;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SurfaceThickness {
    /// Planar patches measured.
    pub patches: usize,
    /// Median / 90th percentile of the per-patch RMS distance to the plane (m), weighted by
    /// point count.
    pub median: f32,
    pub p90: f32,
}

/// Measures surface thickness with `cell`-sized cubes (0.3–0.5 m works well indoors).
pub fn surface_thickness(points: &[LidarPoint], cell: f32) -> SurfaceThickness {
    #[derive(Default, Clone, Copy)]
    struct Moments {
        n: u32,
        sum: DVec3,
        // xx, xy, xz, yy, yz, zz
        sq: [f64; 6],
    }
    let mut cells: FxHashMap<IVec3, Moments> = FxHashMap::default();
    let step = (points.len() / 4_000_000).max(1);
    for p in points.iter().step_by(step) {
        let v = p.position();
        let key = (v / cell).floor().as_ivec3();
        // Accumulate relative to the cell corner for numerical stability.
        let d = (v - key.as_vec3() * cell).as_dvec3();
        let m = cells.entry(key).or_default();
        m.n += 1;
        m.sum += d;
        m.sq[0] += d.x * d.x;
        m.sq[1] += d.x * d.y;
        m.sq[2] += d.x * d.z;
        m.sq[3] += d.y * d.y;
        m.sq[4] += d.y * d.z;
        m.sq[5] += d.z * d.z;
    }

    let mut samples: Vec<(f32, u32)> = Vec::new();
    for m in cells.values() {
        if m.n < 40 {
            continue;
        }
        let n = m.n as f64;
        let c = m.sum / n;
        let s = &m.sq;
        let cov = [
            [s[0] / n - c.x * c.x, s[1] / n - c.x * c.y, s[2] / n - c.x * c.z],
            [s[1] / n - c.x * c.y, s[3] / n - c.y * c.y, s[4] / n - c.y * c.z],
            [s[2] / n - c.x * c.z, s[4] / n - c.y * c.z, s[5] / n - c.z * c.z],
        ];
        let (vals, _) = sym_eigen3(cov);
        let extent = (cell as f64 * 0.25).powi(2);
        // A planar patch: spread out in two directions, thin in the third.
        if vals[1] > extent && vals[0] < 0.1 * vals[1] {
            samples.push((vals[0].max(0.0).sqrt() as f32, m.n));
        }
    }
    if samples.is_empty() {
        return SurfaceThickness::default();
    }
    samples.sort_by(|a, b| a.0.total_cmp(&b.0));
    let total: u64 = samples.iter().map(|s| s.1 as u64).sum();
    let quantile = |q: f64| {
        let target = (total as f64 * q) as u64;
        let mut acc = 0u64;
        for &(v, n) in &samples {
            acc += n as u64;
            if acc >= target {
                return v;
            }
        }
        samples.last().unwrap().0
    };
    SurfaceThickness { patches: samples.len(), median: quantile(0.5), p90: quantile(0.9) }
}
