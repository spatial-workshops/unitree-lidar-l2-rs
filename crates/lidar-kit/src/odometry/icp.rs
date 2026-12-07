//! Point-to-point ICP against a [`VoxelMap`], solved with Gauss-Newton on SE(3) and a
//! Geman-McClure robust kernel (the scheme used by KISS-ICP).

use super::pose::{quat_exp, Pose};
use super::voxel_map::VoxelMap;
use glam::{Mat3, Vec3};
use rayon::prelude::*;

#[derive(Debug, Clone, Copy)]
pub struct IcpResult {
    pub pose: Pose,
    pub correspondences: usize,
    pub iterations: usize,
    pub rmse: f32,
}

/// Normal-equation accumulator (one per parallel chunk).
#[derive(Clone, Copy)]
struct Accumulator {
    h: [f64; 36],
    g: [f64; 6],
    n: usize,
    sum_sq: f64,
}

impl Accumulator {
    const ZERO: Accumulator = Accumulator { h: [0.0; 36], g: [0.0; 6], n: 0, sum_sq: 0.0 };

    fn merge(mut self, o: Accumulator) -> Accumulator {
        for k in 0..36 {
            self.h[k] += o.h[k];
        }
        for k in 0..6 {
            self.g[k] += o.g[k];
        }
        self.n += o.n;
        self.sum_sq += o.sum_sq;
        self
    }

    /// Jacobian row: e_axis in the translation block, `rot` in the rotation block.
    #[inline(always)]
    fn accumulate(&mut self, axis: usize, rot: Vec3, residual: f32, weight: f64) {
        let h = &mut self.h;
        let wr = weight * residual as f64;
        let (rx, ry, rz) = (rot.x as f64, rot.y as f64, rot.z as f64);
        h[axis * 6 + axis] += weight;
        h[axis * 6 + 3] += weight * rx;
        h[axis * 6 + 4] += weight * ry;
        h[axis * 6 + 5] += weight * rz;
        h[3 * 6 + axis] += weight * rx;
        h[4 * 6 + axis] += weight * ry;
        h[5 * 6 + axis] += weight * rz;
        h[3 * 6 + 3] += weight * rx * rx;
        h[3 * 6 + 4] += weight * rx * ry;
        h[3 * 6 + 5] += weight * rx * rz;
        h[4 * 6 + 3] += weight * ry * rx;
        h[4 * 6 + 4] += weight * ry * ry;
        h[4 * 6 + 5] += weight * ry * rz;
        h[5 * 6 + 3] += weight * rz * rx;
        h[5 * 6 + 4] += weight * rz * ry;
        h[5 * 6 + 5] += weight * rz * rz;
        self.g[axis] += wr;
        self.g[3] += wr * rx;
        self.g[4] += wr * ry;
        self.g[5] += wr * rz;
    }
}

/// Registers `source` (sensor frame) to `map` (world frame), starting from `initial`.
pub fn register(
    source: &[Vec3],
    map: &VoxelMap,
    initial: Pose,
    max_correspondence_distance: f32,
    kernel: f32,
    max_iterations: usize,
    convergence: f32,
) -> IcpResult {
    let mut pose = initial;
    let max_d2 = max_correspondence_distance * max_correspondence_distance;
    let k2 = kernel * kernel;
    let mut correspondences = 0;
    let mut rmse = 0.0f32;
    let mut iteration = 0;
    // Split the correspondence search across cores; each chunk owns its accumulator.
    let chunk = 256.max(source.len() / (4 * rayon::current_num_threads()).max(1));

    while iteration < max_iterations {
        iteration += 1;
        let r = Mat3::from_quat(pose.rotation);
        let t = pose.translation;

        let acc = source
            .par_chunks(chunk)
            .map(|pts| {
                let mut acc = Accumulator::ZERO;
                for &p in pts {
                    let w = r * p + t;
                    let Some((m, r2)) = map.nearest(w) else { continue };
                    if r2 >= max_d2 {
                        continue;
                    }
                    let res = w - m;
                    let weight = (k2 / ((kernel + r2) * (kernel + r2))) as f64;
                    acc.n += 1;
                    acc.sum_sq += r2 as f64;
                    // Rows of the 3x6 Jacobian d r / d(v, ω) = [ I | -[w]x ].
                    acc.accumulate(0, Vec3::new(0.0, w.z, -w.y), res.x, weight);
                    acc.accumulate(1, Vec3::new(-w.z, 0.0, w.x), res.y, weight);
                    acc.accumulate(2, Vec3::new(w.y, -w.x, 0.0), res.z, weight);
                }
                acc
            })
            .reduce(|| Accumulator::ZERO, Accumulator::merge);

        correspondences = acc.n;
        rmse = if acc.n > 0 { (acc.sum_sq / acc.n as f64).sqrt() as f32 } else { 0.0 };
        if acc.n < 6 {
            break;
        }
        let b = acc.g.map(|v| -v);
        let Some(delta) = solve6(&acc.h, &b) else { break };

        let v = Vec3::new(delta[0] as f32, delta[1] as f32, delta[2] as f32);
        let omega = Vec3::new(delta[3] as f32, delta[4] as f32, delta[5] as f32);
        let dq = quat_exp(omega);
        pose = Pose::new((dq * pose.rotation).normalize(), dq * pose.translation + v);

        if v.length() + omega.length() < convergence {
            break;
        }
    }
    IcpResult { pose, correspondences, iterations: iteration, rmse }
}

/// Solves the symmetric positive-definite 6x6 system H x = b (Cholesky, lightly damped).
pub fn solve6(h: &[f64; 36], b: &[f64; 6]) -> Option<[f64; 6]> {
    let mut l = [0.0f64; 36];
    let trace: f64 = (0..6).map(|i| h[i * 7]).sum();
    let damping = 1e-9 * trace + 1e-12;
    for i in 0..6 {
        for j in 0..=i {
            let mut sum = h[i * 6 + j] + if i == j { damping } else { 0.0 };
            for k in 0..j {
                sum -= l[i * 6 + k] * l[j * 6 + k];
            }
            if i == j {
                if sum <= 0.0 {
                    return None;
                }
                l[i * 6 + i] = sum.sqrt();
            } else {
                l[i * 6 + j] = sum / l[j * 6 + j];
            }
        }
    }
    let mut y = [0.0f64; 6];
    for i in 0..6 {
        let mut sum = b[i];
        for k in 0..i {
            sum -= l[i * 6 + k] * y[k];
        }
        y[i] = sum / l[i * 6 + i];
    }
    let mut x = [0.0f64; 6];
    for i in (0..6).rev() {
        let mut sum = y[i];
        for k in i + 1..6 {
            sum -= l[k * 6 + i] * x[k];
        }
        x[i] = sum / l[i * 6 + i];
    }
    Some(x)
}
