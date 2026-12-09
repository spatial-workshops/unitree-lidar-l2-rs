use glam::{IVec3, Vec3};
use rustc_hash::FxHashSet;

const EMPTY: u64 = u64::MAX;

/// Sparse voxel grid storing a few points per voxel, with fast nearest-neighbour lookup.
/// This is the "local map" that new frames are registered against (KISS-ICP style).
///
/// Uses its own open-addressing hash table: ICP performs millions of lookups per second.
#[derive(Debug, Clone)]
pub struct VoxelMap {
    voxel_size: f32,
    max_points_per_voxel: usize,
    keys: Vec<u64>,
    slots: Vec<i32>,
    mask: usize,
    occupied: usize,
    voxel_keys: Vec<u64>,
    counts: Vec<u8>,
    /// voxel_count * max_points_per_voxel
    points: Vec<Vec3>,
}

impl VoxelMap {
    pub fn new(voxel_size: f32, max_points_per_voxel: usize) -> Self {
        Self::with_capacity(voxel_size, max_points_per_voxel, 1 << 16)
    }

    pub fn with_capacity(voxel_size: f32, max_points_per_voxel: usize, initial_capacity: usize) -> Self {
        let cap = initial_capacity.max(1).next_power_of_two();
        Self {
            voxel_size,
            max_points_per_voxel: max_points_per_voxel.clamp(1, 255),
            keys: vec![EMPTY; cap],
            slots: vec![-1; cap],
            mask: cap - 1,
            occupied: 0,
            voxel_keys: Vec::new(),
            counts: Vec::new(),
            points: Vec::new(),
        }
    }

    pub fn voxel_size(&self) -> f32 {
        self.voxel_size
    }
    pub fn voxel_count(&self) -> usize {
        self.voxel_keys.len()
    }
    pub fn is_empty(&self) -> bool {
        self.voxel_keys.is_empty()
    }

    #[inline(always)]
    fn coords(&self, p: Vec3) -> IVec3 {
        (p / self.voxel_size).floor().as_ivec3()
    }

    #[inline(always)]
    fn key(c: IVec3) -> u64 {
        const O: i64 = 1 << 20;
        let x = ((c.x as i64 + O) as u64) & 0x1F_FFFF;
        let y = ((c.y as i64 + O) as u64) & 0x1F_FFFF;
        let z = ((c.z as i64 + O) as u64) & 0x1F_FFFF;
        x | (y << 21) | (z << 42)
    }

    #[inline(always)]
    fn hash(&self, k: u64) -> usize {
        (k.wrapping_mul(0x9E37_79B9_7F4A_7C15) >> 20) as usize & self.mask
    }

    #[inline(always)]
    fn find(&self, k: u64) -> i32 {
        let mut i = self.hash(k);
        loop {
            let existing = self.keys[i];
            if existing == k {
                return self.slots[i];
            }
            if existing == EMPTY {
                return -1;
            }
            i = (i + 1) & self.mask;
        }
    }

    fn insert_slot(&mut self, k: u64) -> usize {
        if (self.occupied + 1) * 2 > self.keys.len() {
            self.grow();
        }
        let mut i = self.hash(k);
        loop {
            let existing = self.keys[i];
            if existing == k {
                return self.slots[i] as usize;
            }
            if existing == EMPTY {
                let v = self.voxel_keys.len();
                self.keys[i] = k;
                self.slots[i] = v as i32;
                self.occupied += 1;
                self.voxel_keys.push(k);
                self.counts.push(0);
                self.points.resize(self.points.len() + self.max_points_per_voxel, Vec3::ZERO);
                return v;
            }
            i = (i + 1) & self.mask;
        }
    }

    fn grow(&mut self) {
        let new_cap = self.keys.len() * 2;
        self.keys = vec![EMPTY; new_cap];
        self.slots = vec![-1; new_cap];
        self.mask = new_cap - 1;
        for v in 0..self.voxel_keys.len() {
            let k = self.voxel_keys[v];
            let mut i = self.hash(k);
            while self.keys[i] != EMPTY {
                i = (i + 1) & self.mask;
            }
            self.keys[i] = k;
            self.slots[i] = v as i32;
        }
    }

    /// Adds points (already in the map frame). Full voxels ignore further points.
    pub fn add(&mut self, new_points: impl IntoIterator<Item = Vec3>) {
        for p in new_points {
            let v = self.insert_slot(Self::key(self.coords(p)));
            let n = self.counts[v] as usize;
            if n < self.max_points_per_voxel {
                self.points[v * self.max_points_per_voxel + n] = p;
                self.counts[v] = (n + 1) as u8;
            }
        }
    }

    /// Nearest stored point to `q` among the 27 surrounding voxels, with its squared distance.
    #[inline]
    pub fn nearest(&self, q: Vec3) -> Option<(Vec3, f32)> {
        let c = self.coords(q);
        let mut best = f32::MAX;
        let mut best_point = Vec3::ZERO;
        for dz in -1..=1 {
            for dy in -1..=1 {
                for dx in -1..=1 {
                    let v = self.find(Self::key(c + IVec3::new(dx, dy, dz)));
                    if v < 0 {
                        continue;
                    }
                    let v = v as usize;
                    let base = v * self.max_points_per_voxel;
                    let n = self.counts[v] as usize;
                    for &p in &self.points[base..base + n] {
                        let d = p.distance_squared(q);
                        if d < best {
                            best = d;
                            best_point = p;
                        }
                    }
                }
            }
        }
        (best < f32::MAX).then_some((best_point, best))
    }

    /// Up to `K` nearest stored points to `q` (closest first) among the 27 surrounding
    /// voxels, ignoring points farther than `sqrt(max_dist2)`. Returns the count found.
    #[inline]
    pub fn knn<const K: usize>(&self, q: Vec3, max_dist2: f32, out: &mut [Vec3; K]) -> usize {
        let c = self.coords(q);
        let mut dist = [f32::MAX; K];
        let mut n = 0usize;
        for dz in -1..=1 {
            for dy in -1..=1 {
                for dx in -1..=1 {
                    let v = self.find(Self::key(c + IVec3::new(dx, dy, dz)));
                    if v < 0 {
                        continue;
                    }
                    let v = v as usize;
                    let base = v * self.max_points_per_voxel;
                    for &p in &self.points[base..base + self.counts[v] as usize] {
                        let d = p.distance_squared(q);
                        if d > max_dist2 || (n == K && d >= dist[K - 1]) {
                            continue;
                        }
                        // Insertion into the sorted list.
                        let mut i = n.min(K - 1);
                        while i > 0 && dist[i - 1] > d {
                            dist[i] = dist[i - 1];
                            out[i] = out[i - 1];
                            i -= 1;
                        }
                        dist[i] = d;
                        out[i] = p;
                        n = (n + 1).min(K);
                    }
                }
            }
        }
        n
    }

    /// Keeps only voxels within `radius` of `center` (bounds memory on long walks).
    pub fn remove_far(&mut self, center: Vec3, radius: f32) {
        let mut kept = VoxelMap::with_capacity(self.voxel_size, self.max_points_per_voxel, self.keys.len() / 2);
        let r2 = radius * radius;
        for v in 0..self.voxel_keys.len() {
            let n = self.counts[v] as usize;
            if n == 0 {
                continue;
            }
            let base = v * self.max_points_per_voxel;
            if self.points[base].distance_squared(center) <= r2 {
                kept.add(self.points[base..base + n].iter().copied());
            }
        }
        *self = kept;
    }

    /// All stored points (for debugging / display).
    pub fn all_points(&self) -> Vec<Vec3> {
        let mut out = Vec::with_capacity(self.voxel_keys.len() * 4);
        for v in 0..self.voxel_keys.len() {
            let base = v * self.max_points_per_voxel;
            out.extend_from_slice(&self.points[base..base + self.counts[v] as usize]);
        }
        out
    }
}

/// Replaces the points in each voxel by their centroid (averages out range noise).
pub fn voxel_centroids(pts: &[Vec3], voxel_size: f32) -> Vec<Vec3> {
    let mut cells: rustc_hash::FxHashMap<IVec3, (Vec3, u32)> = rustc_hash::FxHashMap::default();
    cells.reserve(pts.len() / 4);
    let mut order = Vec::new();
    for &p in pts {
        let key = (p / voxel_size).floor().as_ivec3();
        let e = cells.entry(key).or_insert_with(|| {
            order.push(key);
            (Vec3::ZERO, 0)
        });
        e.0 += p;
        e.1 += 1;
    }
    order
        .iter()
        .map(|k| {
            let (s, n) = cells[k];
            s / n as f32
        })
        .collect()
}

/// Keeps one point per voxel (the first one seen) — a cheap, order-preserving downsample.
pub fn voxel_downsample(pts: &[Vec3], voxel_size: f32) -> Vec<Vec3> {
    let mut seen: FxHashSet<IVec3> = FxHashSet::default();
    seen.reserve(pts.len() / 2);
    let mut out = Vec::with_capacity(pts.len() / 2);
    for &p in pts {
        if seen.insert((p / voxel_size).floor().as_ivec3()) {
            out.push(p);
        }
    }
    out
}
