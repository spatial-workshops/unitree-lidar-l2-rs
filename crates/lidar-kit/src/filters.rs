//! Clean-up filters for finished scans. They never change the scan itself: [`apply`] returns a
//! new cloud, so the original can be shown and compared at any time.
//!
//! The stages run in this order, each optional:
//!
//! 1. **Drop stray points**: returns weaker than an intensity cutoff, and isolated points with
//!    fewer than [`STRAY_MIN_NEIGHBOURS`] others nearby. These are mostly "mixed pixels",
//!    where the beam half-hit an edge and half the background, plus dust and reflections.
//! 2. **Prefer close measurements**: a handheld scan sees most surfaces several times, from
//!    near and far and at different angles. Range noise and the effect of small tracking
//!    errors grow with distance and at glancing angles, so in each small cell only the
//!    best-placed observations are kept. Needs to know where the lidar was ([`Viewpoints`]).
//! 3. **Surface smoothing**: each point is moved onto the plane fitted to its neighbourhood
//!    (a few centimetres across), the usual "moving least squares" denoising. Near edges and
//!    corners, a point is snapped to whichever of the surfaces meeting there it lies on;
//!    where no flat surface fits (small or rounded objects) it stays where it is.
//! 4. **Voxel averaging**: all points in each small cubic cell are replaced by their average.
//!
//! Neighbourhoods are found with a sorted hash grid and the heavy loops run on all cores, so
//! a few million points take a second or two.

#![allow(clippy::needless_range_loop)] // 3×3 matrix code reads best with indices

use crate::cloud::{LidarPoint, Viewpoints};
use crate::odometry::linalg::sym_eigen3;
use glam::{DVec3, IVec3, Vec3};
use rayon::prelude::*;
use rustc_hash::FxHashMap;
use serde::{Deserialize, Serialize};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

/// Which filters to run, and their sizes. Every field has a default, so older settings files
/// still load.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FilterSettings {
    pub drop_strays: bool,
    /// With `drop_strays`: returns weaker than this (0–255) are dropped. 0 keeps them all.
    pub min_intensity: f32,
    pub prefer_close: bool,
    pub smooth: bool,
    /// Neighbourhood radius for surface smoothing (m).
    pub smooth_radius: f32,
    pub voxel: bool,
    /// Cell size for voxel averaging (m).
    pub voxel_size: f32,
}

impl Default for FilterSettings {
    fn default() -> Self {
        Self {
            drop_strays: true,
            min_intensity: 0.0,
            // Off until it proves itself on real data: the simulator's noise barely depends on
            // range or angle, so there it only thins the cloud.
            prefer_close: false,
            smooth: true,
            smooth_radius: 0.05,
            voxel: false,
            voxel_size: 0.02,
        }
    }
}

impl FilterSettings {
    /// Whether any filter is on.
    pub fn any(&self) -> bool {
        self.drop_strays || self.prefer_close || self.smooth || self.voxel
    }
}

/// What a filter run did.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct FilterReport {
    pub input: usize,
    /// Dropped by the intensity cutoff.
    pub weak_removed: usize,
    /// The intensity cutoff would have removed most of the cloud (e.g. the lidar's grayscale
    /// output is off and every intensity is 0), so it was not applied.
    pub intensity_skipped: bool,
    /// Isolated points dropped.
    pub strays_removed: usize,
    /// Dropped because the same spot was measured from closer / more head-on.
    pub far_removed: usize,
    /// "Prefer close" was asked for but the cloud doesn't say where the lidar was.
    pub prefer_close_skipped: bool,
    /// Points moved onto a fitted surface.
    pub smoothed: usize,
    pub output: usize,
    pub seconds: f64,
}

/// Isolation test: a point needs this many others within [`STRAY_RADIUS`]…
pub const STRAY_MIN_NEIGHBOURS: usize = 3;
/// …metres, widened by [`STRAY_RADIUS_PER_METRE`] per metre of range (the L2's points
/// spread out with distance) up to [`STRAY_MAX_RADIUS`].
pub const STRAY_RADIUS: f32 = 0.05;
pub const STRAY_RADIUS_PER_METRE: f32 = 0.01;
pub const STRAY_MAX_RADIUS: f32 = 0.15;

/// "Prefer close" compares observations within cells of this size (m)…
pub const CLOSE_CELL: f32 = 0.1;
/// …keeping those whose cost (range ÷ cos(incidence)) is within this factor of the best…
pub const CLOSE_RATIO: f32 = 1.5;
/// …or within this many metres of it (so close-range cells aren't thinned for nothing)…
pub const CLOSE_MARGIN: f32 = 0.3;
/// …and always at least this many per cell.
pub const CLOSE_MIN_KEEP: usize = 8;
/// Incidence cosines below this count as this (beyond ~75°, everything is "glancing").
const MIN_COS: f32 = 0.25;

/// A neighbourhood counts as flat when its smallest spread is under this fraction of the
/// middle one.
const PLANARITY: f64 = 0.15;
/// Points farther than this many plane thicknesses from the plane belong to something else.
const OUTLIER_SIGMAS: f32 = 3.0;
/// Fewest points for a usable plane fit.
const MIN_PLANE_POINTS: f64 = 10.0;

/// Runs the enabled filters on `points`. `viewpoints` says where each point was measured from
/// (for "prefer close" and range-aware stray removal). Returns `None` if `cancel` was set.
pub fn apply(
    points: &[LidarPoint],
    viewpoints: &Viewpoints,
    settings: &FilterSettings,
    cancel: &AtomicBool,
) -> Option<(Vec<LidarPoint>, FilterReport)> {
    let started = Instant::now();
    let mut report = FilterReport { input: points.len(), ..Default::default() };
    let mut pts = points.to_vec();
    // Original index of each surviving point (for its viewpoint).
    let mut idx: Vec<u32> = (0..points.len() as u32).collect();
    let cancelled = || cancel.load(Ordering::Relaxed);

    if settings.drop_strays {
        if settings.min_intensity > 0.0 {
            let keep: Vec<bool> = pts.par_iter().map(|p| p.intensity >= settings.min_intensity).collect();
            let weak = keep.iter().filter(|k| !**k).count();
            if weak * 2 > pts.len() {
                report.intensity_skipped = true;
            } else {
                report.weak_removed = weak;
                retain(&mut pts, &mut idx, &keep);
            }
        }
        if cancelled() {
            return None;
        }
        let keep = isolation_mask(&pts, &idx, viewpoints);
        report.strays_removed = keep.iter().filter(|k| !**k).count();
        retain(&mut pts, &mut idx, &keep);
    }
    if cancelled() {
        return None;
    }

    if settings.prefer_close {
        if viewpoints.is_known() {
            let keep = prefer_close_mask(&pts, &idx, viewpoints);
            report.far_removed = keep.iter().filter(|k| !**k).count();
            retain(&mut pts, &mut idx, &keep);
        } else {
            report.prefer_close_skipped = true;
        }
    }
    if cancelled() {
        return None;
    }

    if settings.smooth && settings.smooth_radius > 0.0 {
        report.smoothed = smooth(&mut pts, settings.smooth_radius);
    }
    if cancelled() {
        return None;
    }

    if settings.voxel && settings.voxel_size > 0.0 {
        pts = voxel_average(&pts, settings.voxel_size);
    }

    report.output = pts.len();
    report.seconds = started.elapsed().as_secs_f64();
    Some((pts, report))
}

fn retain(pts: &mut Vec<LidarPoint>, idx: &mut Vec<u32>, keep: &[bool]) {
    let mut k = keep.iter();
    pts.retain(|_| *k.next().unwrap());
    let mut k = keep.iter();
    idx.retain(|_| *k.next().unwrap());
}

// --- Spatial grid ---

/// Points bucketed into cubic cells: `order` lists point indices cell by cell.
struct Grid {
    inv_size: f32,
    lookup: FxHashMap<u64, u32>,
    cells: Vec<Cell>,
    order: Vec<u32>,
}

#[derive(Clone, Copy)]
struct Cell {
    coords: IVec3,
    start: u32,
    len: u32,
}

#[inline]
fn cell_key(c: IVec3) -> u64 {
    const O: i64 = 1 << 20;
    let x = ((c.x as i64 + O) as u64) & 0x1F_FFFF;
    let y = ((c.y as i64 + O) as u64) & 0x1F_FFFF;
    let z = ((c.z as i64 + O) as u64) & 0x1F_FFFF;
    x | (y << 21) | (z << 42)
}

impl Grid {
    fn build(pts: &[LidarPoint], size: f32) -> Grid {
        let inv_size = 1.0 / size;
        let mut keyed: Vec<(u64, u32)> = pts
            .par_iter()
            .enumerate()
            .map(|(i, p)| (cell_key((p.position() * inv_size).floor().as_ivec3()), i as u32))
            .collect();
        keyed.par_sort_unstable();
        let mut cells = Vec::new();
        let mut start = 0;
        for i in 1..=keyed.len() {
            if i == keyed.len() || keyed[i].0 != keyed[start].0 {
                let p = pts[keyed[start].1 as usize].position();
                let coords = (p * inv_size).floor().as_ivec3();
                cells.push(Cell { coords, start: start as u32, len: (i - start) as u32 });
                start = i;
            }
        }
        let mut lookup = FxHashMap::default();
        lookup.reserve(cells.len());
        for (i, c) in cells.iter().enumerate() {
            lookup.insert(cell_key(c.coords), i as u32);
        }
        Grid { inv_size, lookup, cells, order: keyed.into_iter().map(|(_, i)| i).collect() }
    }

    #[inline]
    fn coords(&self, p: Vec3) -> IVec3 {
        (p * self.inv_size).floor().as_ivec3()
    }

    #[inline]
    fn cell_id(&self, c: IVec3) -> Option<usize> {
        self.lookup.get(&cell_key(c)).map(|&i| i as usize)
    }

    #[inline]
    fn members(&self, cell: usize) -> &[u32] {
        let c = self.cells[cell];
        &self.order[c.start as usize..(c.start + c.len) as usize]
    }
}

// --- 1. Stray points ---

fn isolation_mask(pts: &[LidarPoint], idx: &[u32], viewpoints: &Viewpoints) -> Vec<bool> {
    let grid = Grid::build(pts, STRAY_RADIUS);
    pts.par_iter()
        .enumerate()
        .map(|(i, p)| {
            let pos = p.position();
            let range = viewpoints.of(idx[i] as usize).map_or(0.0, |v| pos.distance(v));
            let radius = (range * STRAY_RADIUS_PER_METRE).clamp(STRAY_RADIUS, STRAY_MAX_RADIUS);
            let r2 = radius * radius;
            let span = (radius * grid.inv_size).ceil() as i32;
            let c = grid.coords(pos);
            let mut found = 0;
            for dz in -span..=span {
                for dy in -span..=span {
                    for dx in -span..=span {
                        let Some(cell) = grid.cell_id(c + IVec3::new(dx, dy, dz)) else { continue };
                        for &j in grid.members(cell) {
                            if j as usize != i && pts[j as usize].position().distance_squared(pos) <= r2 {
                                found += 1;
                                if found >= STRAY_MIN_NEIGHBOURS {
                                    return true;
                                }
                            }
                        }
                    }
                }
            }
            false
        })
        .collect()
}

// --- Planes from cell moments ---

/// Count, mean and scatter (sum of outer products about the mean) of a cell's points.
#[derive(Clone, Copy, Default)]
struct Moments {
    n: f64,
    mean: DVec3,
    scatter: [[f64; 3]; 3],
}

impl Moments {
    fn of(pts: &[LidarPoint], members: &[u32]) -> Moments {
        let n = members.len() as f64;
        let mean = members.iter().fold(DVec3::ZERO, |s, &j| s + pts[j as usize].position().as_dvec3()) / n;
        let mut scatter = [[0.0; 3]; 3];
        for &j in members {
            let d = pts[j as usize].position().as_dvec3() - mean;
            let d = [d.x, d.y, d.z];
            for a in 0..3 {
                for b in a..3 {
                    scatter[a][b] += d[a] * d[b];
                }
            }
        }
        Moments { n, mean, scatter }
    }
}

/// A plane fitted to a neighbourhood: n·(p − centroid) is the signed distance.
#[derive(Clone, Copy)]
struct Plane {
    centroid: Vec3,
    normal: Vec3,
    /// RMS distance of the neighbourhood's points from the plane (m).
    thickness: f32,
    flat: bool,
}

/// Moments of every cell of `grid`.
fn cell_moments(grid: &Grid, pts: &[LidarPoint]) -> Vec<Moments> {
    (0..grid.cells.len()).into_par_iter().map(|c| Moments::of(pts, grid.members(c))).collect()
}

/// The 3×3×3 cells around `cell` with their weights (towards the middle: exp(−d²/2) for
/// d = 0, 1, √2, √3 cells).
fn neighbourhood(grid: &Grid, cell: usize) -> ([(f64, usize); 27], usize) {
    let centre = grid.cells[cell].coords;
    let mut out = [(0.0, 0); 27];
    let mut count = 0;
    for dz in -1..=1i32 {
        for dy in -1..=1i32 {
            for dx in -1..=1i32 {
                if let Some(other) = grid.cell_id(centre + IVec3::new(dx, dy, dz)) {
                    out[count] = ((-0.5 * (dx * dx + dy * dy + dz * dz) as f64).exp(), other);
                    count += 1;
                }
            }
        }
    }
    (out, count)
}

/// Plane from a weighted mean and covariance (upper triangle filled).
fn plane_from(mean: DVec3, mut cov: [[f64; 3]; 3]) -> Option<Plane> {
    for a in 0..3 {
        for b in 0..a {
            cov[a][b] = cov[b][a];
        }
    }
    let (values, vectors) = sym_eigen3(cov);
    let normal = DVec3::from_array(vectors[0]).normalize_or_zero();
    if normal == DVec3::ZERO {
        return None;
    }
    Some(Plane {
        centroid: mean.as_vec3(),
        normal: normal.as_vec3(),
        thickness: values[0].max(0.0).sqrt() as f32,
        flat: values[0] < PLANARITY * values[1],
    })
}

/// The plane through the 3×3×3 cells around `cell`, from the cells' moments.
fn neighbourhood_plane(grid: &Grid, moments: &[Moments], cell: usize) -> Option<Plane> {
    let (cells, count) = neighbourhood(grid, cell);
    let parts = &cells[..count];
    let points: f64 = parts.iter().map(|&(_, c)| moments[c].n).sum();
    if points < MIN_PLANE_POINTS {
        return None;
    }
    let weight: f64 = parts.iter().map(|&(w, c)| w * moments[c].n).sum();
    let mean = parts.iter().fold(DVec3::ZERO, |s, &(w, c)| s + moments[c].mean * (w * moments[c].n)) / weight;
    let mut cov = [[0.0; 3]; 3];
    for &(w, c) in parts {
        let m = &moments[c];
        let d = m.mean - mean;
        let d = [d.x, d.y, d.z];
        for a in 0..3 {
            for b in a..3 {
                cov[a][b] += w * (m.scatter[a][b] + m.n * d[a] * d[b]) / weight;
            }
        }
    }
    plane_from(mean, cov)
}

// --- 2. Prefer close ---

fn prefer_close_mask(pts: &[LidarPoint], idx: &[u32], viewpoints: &Viewpoints) -> Vec<bool> {
    let grid = Grid::build(pts, CLOSE_CELL);
    let moments = cell_moments(&grid, pts);
    let dropped: Vec<u32> = (0..grid.cells.len())
        .into_par_iter()
        .flat_map_iter(|cell| {
            let members = grid.members(cell);
            let mut out = Vec::new();
            if members.len() <= CLOSE_MIN_KEEP {
                return out.into_iter();
            }
            // Surface normal from a wider neighbourhood (a 10 cm cell is too small to fit a
            // plane through 2 cm noise).
            let normal = neighbourhood_plane(&grid, &moments, cell).filter(|p| p.flat).map(|p| p.normal);
            let mut costs: Vec<(f32, u32)> = members
                .iter()
                .map(|&j| {
                    let p = pts[j as usize].position();
                    let Some(v) = viewpoints.of(idx[j as usize] as usize) else { return (0.0, j) };
                    let ray = p - v;
                    let range = ray.length();
                    let cos = normal.map_or(1.0, |n| (n.dot(ray) / range.max(1e-6)).abs());
                    (range / cos.max(MIN_COS), j)
                })
                .collect();
            costs.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
            let best = costs[0].0;
            let limit = (best * CLOSE_RATIO).max(best + CLOSE_MARGIN).max(costs[CLOSE_MIN_KEEP - 1].0);
            out.extend(costs.iter().filter(|(c, _)| *c > limit).map(|(_, j)| *j));
            out.into_iter()
        })
        .collect();
    let mut keep = vec![true; pts.len()];
    for j in dropped {
        keep[j as usize] = false;
    }
    keep
}

// --- 3. Surface smoothing ---

/// Moves points onto the local surface. Returns how many were moved.
fn smooth(pts: &mut [LidarPoint], radius: f32) -> usize {
    // Planes are fitted per cell over its 3×3×3 neighbourhood (so about ±radius around each
    // point), then blended between the eight nearest cell centres so there are no seams.
    let grid = Grid::build(pts, radius);
    let moments = cell_moments(&grid, pts);
    let planes: Vec<Option<Plane>> = (0..grid.cells.len())
        .into_par_iter()
        .map(|c| neighbourhood_plane(&grid, &moments, c).filter(|p| p.flat))
        .collect();
    let moved: Vec<Option<Vec3>> = pts.par_iter().map(|p| smoothed_position(&grid, &planes, p.position())).collect();
    let mut count = 0;
    for (p, m) in pts.iter_mut().zip(moved) {
        if let Some(v) = m {
            (p.x, p.y, p.z) = (v.x, v.y, v.z);
            count += 1;
        }
    }
    count
}

/// Signed distance from `pos` to `plane`, if `pos` plausibly lies on it.
#[inline]
fn on_plane(plane: &Plane, pos: Vec3) -> Option<f32> {
    let dist = plane.normal.dot(pos - plane.centroid);
    (dist.abs() <= OUTLIER_SIGMAS * plane.thickness + 0.005).then_some(dist)
}

/// Normals closer than this (cos ≈ 25°) belong to the same surface.
const SAME_SURFACE_COS: f32 = 0.9;

fn smoothed_position(grid: &Grid, planes: &[Option<Plane>], pos: Vec3) -> Option<Vec3> {
    // Flat planes of the eight cells around the point that it lies on, with trilinear weights.
    let u = pos * grid.inv_size - Vec3::splat(0.5);
    let base = u.floor();
    let f = u - base;
    let base = base.as_ivec3();
    let mut found = Vec::with_capacity(8);
    for corner in 0..8 {
        let d = IVec3::new(corner & 1, (corner >> 1) & 1, (corner >> 2) & 1);
        let Some(plane) = grid.cell_id(base + d).and_then(|c| planes[c]) else { continue };
        let Some(dist) = on_plane(&plane, pos) else { continue };
        let w = (if d.x == 1 { f.x } else { 1.0 - f.x })
            * (if d.y == 1 { f.y } else { 1.0 - f.y })
            * (if d.z == 1 { f.z } else { 1.0 - f.z });
        found.push((w, plane, dist));
    }
    if found.is_empty() {
        // Near an edge or corner the neighbourhoods aren't flat: look a little further out
        // for the surfaces that meet there, weighting planes by how close their cells are.
        let own = grid.coords(pos);
        let r2 = 1.0 / (grid.inv_size * grid.inv_size);
        for dz in -2..=2 {
            for dy in -2..=2 {
                for dx in -2..=2 {
                    let Some(plane) = grid.cell_id(own + IVec3::new(dx, dy, dz)).and_then(|c| planes[c]) else {
                        continue;
                    };
                    if let Some(dist) = on_plane(&plane, pos) {
                        let w = (-0.5 * plane.centroid.distance_squared(pos) / r2).exp();
                        found.push((w, plane, dist));
                    }
                }
            }
        }
    }
    // Where surfaces meet, the point belongs to the one it is closest to; then blend that
    // surface's planes.
    let (_, surface, _) = *found.iter().min_by(|a, b| a.2.abs().total_cmp(&b.2.abs()))?;
    let (mut shift, mut total) = (Vec3::ZERO, 0.0f32);
    for (w, p, d) in &found {
        if p.normal.dot(surface.normal).abs() >= SAME_SURFACE_COS {
            shift += *w * *d * p.normal;
            total += *w;
        }
    }
    (total > 1e-9).then(|| pos - shift / total)
}

// --- 4. Voxel averaging ---

fn voxel_average(pts: &[LidarPoint], size: f32) -> Vec<LidarPoint> {
    let grid = Grid::build(pts, size);
    (0..grid.cells.len())
        .into_par_iter()
        .map(|c| {
            let members = grid.members(c);
            let n = members.len() as f64;
            let (sum, intensity) = members.iter().fold((DVec3::ZERO, 0.0f64), |(s, i), &j| {
                let p = &pts[j as usize];
                (s + p.position().as_dvec3(), i + p.intensity as f64)
            });
            let m = (sum / n).as_vec3();
            LidarPoint::new(m.x, m.y, m.z, (intensity / n) as f32)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic pseudo-random numbers in [0, 1).
    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> f32 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((self.0 >> 40) as f32) / (1u64 << 24) as f32
        }
        fn gauss(&mut self) -> f32 {
            let (u, v) = (self.next().max(1e-7), self.next());
            (-2.0 * u.ln()).sqrt() * (std::f32::consts::TAU * v).cos()
        }
    }

    fn run(pts: &[LidarPoint], vp: &Viewpoints, s: FilterSettings) -> (Vec<LidarPoint>, FilterReport) {
        apply(pts, vp, &s, &AtomicBool::new(false)).unwrap()
    }

    const NONE: FilterSettings = FilterSettings {
        drop_strays: false,
        min_intensity: 0.0,
        prefer_close: false,
        smooth: false,
        smooth_radius: 0.1,
        voxel: false,
        voxel_size: 0.02,
    };

    /// A 2 × 2 m wall at x = 0 with Gaussian noise of `sigma` along its normal.
    fn wall(n: usize, sigma: f32, rng: &mut Rng) -> Vec<LidarPoint> {
        (0..n).map(|_| LidarPoint::new(sigma * rng.gauss(), 2.0 * rng.next() - 1.0, 2.0 * rng.next(), 50.0)).collect()
    }

    fn rms_x(pts: &[LidarPoint]) -> f32 {
        (pts.iter().map(|p| p.x * p.x).sum::<f32>() / pts.len() as f32).sqrt()
    }

    #[test]
    fn smoothing_flattens_a_noisy_wall() {
        let mut rng = Rng(1);
        let pts = wall(200_000, 0.02, &mut rng);
        let (out, report) = run(&pts, &Viewpoints::Unknown, FilterSettings { smooth: true, ..NONE });
        assert_eq!(out.len(), pts.len());
        let (before, after) = (rms_x(&pts), rms_x(&out));
        assert!(after < 0.004, "rms {before} → {after}");
        assert!(report.smoothed > pts.len() * 9 / 10);
    }

    #[test]
    fn smoothing_leaves_a_corner_sharp() {
        // Two noiseless walls meeting at a right angle: nothing should be pulled off them.
        let mut rng = Rng(2);
        let mut pts = Vec::new();
        for _ in 0..100_000 {
            let (a, z) = (2.0 * rng.next(), 2.0 * rng.next());
            pts.push(LidarPoint::new(a, 0.0, z, 50.0));
            pts.push(LidarPoint::new(0.0, a, z, 50.0));
        }
        let (out, _) = run(&pts, &Viewpoints::Unknown, FilterSettings { smooth: true, ..NONE });
        let worst = out.iter().map(|p| p.x.min(p.y).abs()).fold(0.0f32, f32::max);
        assert!(worst < 0.002, "a point moved {worst} m off its wall");
    }

    #[test]
    fn smoothing_sharpens_a_noisy_corner() {
        // Two noisy walls meeting at a right angle: points near the corner should end up on
        // their own wall, not in a rounded blob.
        let mut rng = Rng(6);
        let mut pts = Vec::new();
        for _ in 0..150_000 {
            let (a, z) = (1.5 * rng.next(), 2.0 * rng.next());
            pts.push(LidarPoint::new(a, 0.015 * rng.gauss(), z, 1.0));
            pts.push(LidarPoint::new(0.015 * rng.gauss(), a, z, 2.0));
        }
        let (out, _) = run(&pts, &Viewpoints::Unknown, FilterSettings { smooth: true, ..NONE });
        // Error = distance to the wall the point came from (marked by its intensity).
        let errors = |cloud: &[LidarPoint], near: bool| {
            let mut e: Vec<f32> = cloud
                .iter()
                .filter(|p| (if p.intensity == 1.0 { p.x } else { p.y } < 0.1) == near)
                .map(|p| if p.intensity == 1.0 { p.y.abs() } else { p.x.abs() })
                .collect();
            e.sort_by(f32::total_cmp);
            e[e.len() * 9 / 10]
        };
        let (before, after) = (errors(&pts, true), errors(&out, true));
        assert!(after < 0.6 * before, "p90 within 10 cm of the corner: {before} → {after}");
        assert!(errors(&out, false) < 0.006, "away from the corner: {}", errors(&out, false));
    }

    #[test]
    fn strays_are_dropped_and_surfaces_kept() {
        let mut rng = Rng(3);
        let mut pts = wall(100_000, 0.005, &mut rng);
        let surface = pts.len();
        for _ in 0..500 {
            pts.push(LidarPoint::new(0.3 + 3.0 * rng.next(), 4.0 * rng.next() - 2.0, 3.0 * rng.next(), 50.0));
        }
        let (out, report) =
            run(&pts, &Viewpoints::Fixed(Vec3::new(3.0, 0.0, 1.0)), FilterSettings { drop_strays: true, ..NONE });
        assert!(report.strays_removed >= 490, "{report:?}");
        assert!(out.len() >= surface - 100, "{report:?}");
    }

    #[test]
    fn intensity_cutoff_is_skipped_when_it_would_empty_the_cloud() {
        let mut rng = Rng(4);
        let mut pts = wall(20_000, 0.005, &mut rng);
        for p in &mut pts {
            p.intensity = 0.0; // grayscale output off
        }
        let s = FilterSettings { drop_strays: true, min_intensity: 5.0, ..NONE };
        let (out, report) = run(&pts, &Viewpoints::Unknown, s);
        assert!(report.intensity_skipped);
        assert!(out.len() > 19_000);
        for p in pts.iter_mut().take(1000) {
            p.intensity = 50.0;
        }
        for p in pts.iter_mut().skip(1000) {
            p.intensity = if p.y > 0.9 { 1.0 } else { 50.0 };
        }
        let (_, report) = run(&pts, &Viewpoints::Unknown, s);
        assert!(!report.intensity_skipped && report.weak_removed > 500, "{report:?}");
    }

    #[test]
    fn prefer_close_drops_far_glancing_views_of_a_surface() {
        // The same wall seen once from 1 m head-on (2 mm noise) and once from 8 m at a
        // glancing angle (3 cm noise).
        let mut rng = Rng(5);
        let near = Vec3::new(1.0, 0.0, 1.0);
        let far = Vec3::new(6.0, -5.0, 1.0);
        let mut pts = wall(50_000, 0.002, &mut rng);
        let mut frames = vec![0u32; pts.len()];
        for p in wall(50_000, 0.03, &mut rng) {
            pts.push(p);
            frames.push(1);
        }
        let vp = Viewpoints::PerFrame { positions: vec![near, far], frame_of_point: frames };
        let (out, report) = run(&pts, &vp, FilterSettings { prefer_close: true, ..NONE });
        assert!(report.far_removed > 40_000, "{report:?}");
        assert!(rms_x(&out) < 0.012, "rms {} → {}", rms_x(&pts), rms_x(&out));
        let (_, report) = run(&pts, &Viewpoints::Unknown, FilterSettings { prefer_close: true, ..NONE });
        assert!(report.prefer_close_skipped && report.far_removed == 0);
    }

    #[test]
    fn voxel_averaging_merges_cells() {
        let pts = vec![
            LidarPoint::new(0.001, 0.001, 0.001, 10.0),
            LidarPoint::new(0.009, 0.009, 0.009, 30.0),
            LidarPoint::new(0.5, 0.5, 0.5, 7.0),
        ];
        let (out, report) = run(&pts, &Viewpoints::Unknown, FilterSettings { voxel: true, voxel_size: 0.01, ..NONE });
        assert_eq!(report.output, 2);
        let merged = out.iter().find(|p| p.x < 0.1).unwrap();
        assert!((merged.x - 0.005).abs() < 1e-6 && (merged.intensity - 20.0).abs() < 1e-4);
    }

    #[test]
    fn cancelling_returns_nothing() {
        let pts = vec![LidarPoint::new(0.0, 0.0, 0.0, 1.0); 10];
        assert!(apply(&pts, &Viewpoints::Unknown, &FilterSettings::default(), &AtomicBool::new(true)).is_none());
    }
}
