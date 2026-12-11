//! Point and cloud types, bounds and colour-range statistics.

use bytemuck::{Pod, Zeroable};
use glam::Vec3;
use serde::{Deserialize, Serialize};
use std::time::SystemTime;

/// A single lidar return. 16 bytes, laid out to be uploaded directly to the GPU.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Default, Pod, Zeroable)]
pub struct LidarPoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    /// Reflectivity, 0–255.
    pub intensity: f32,
}

impl LidarPoint {
    pub const fn new(x: f32, y: f32, z: f32, intensity: f32) -> Self {
        Self { x, y, z, intensity }
    }

    #[inline]
    pub fn position(&self) -> Vec3 {
        Vec3::new(self.x, self.y, self.z)
    }

    #[inline]
    pub fn distance(&self) -> f32 {
        (self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoundingBox {
    pub min: Vec3,
    pub max: Vec3,
}

impl BoundingBox {
    pub fn center(&self) -> Vec3 {
        (self.min + self.max) * 0.5
    }
    pub fn size(&self) -> Vec3 {
        self.max - self.min
    }
    pub fn radius(&self) -> f32 {
        0.5 * self.size().length()
    }

    pub fn of(points: &[LidarPoint]) -> Option<BoundingBox> {
        let first = points.first()?.position();
        let (mut lo, mut hi) = (first, first);
        for p in points {
            let v = p.position();
            lo = lo.min(v);
            hi = hi.max(v);
        }
        Some(BoundingBox { min: lo, max: hi })
    }
}

/// Where the lidar was when each point of a cloud was measured. Clean-up filters use it to
/// judge how far away, and at what angle, a point was seen.
#[derive(Debug, Clone, Default, PartialEq)]
pub enum Viewpoints {
    /// E.g. a cloud read from a file.
    #[default]
    Unknown,
    /// Every point was measured from here (a static scan: the lidar's origin).
    Fixed(Vec3),
    /// Handheld scan: the lidar's position per frame, and each point's frame.
    PerFrame { positions: Vec<Vec3>, frame_of_point: Vec<u32> },
}

impl Viewpoints {
    pub fn is_known(&self) -> bool {
        !matches!(self, Viewpoints::Unknown)
    }

    /// Where point `i` was measured from.
    #[inline]
    pub fn of(&self, i: usize) -> Option<Vec3> {
        match self {
            Viewpoints::Unknown => None,
            Viewpoints::Fixed(p) => Some(*p),
            Viewpoints::PerFrame { positions, frame_of_point } => {
                frame_of_point.get(i).and_then(|&f| positions.get(f as usize)).copied()
            }
        }
    }
}

/// A captured point cloud plus some metadata.
#[derive(Debug, Clone)]
pub struct PointCloud {
    pub points: Vec<LidarPoint>,
    pub captured_at: SystemTime,
    /// Seconds.
    pub duration: f64,
    pub viewpoints: Viewpoints,
}

impl PointCloud {
    pub fn new(points: Vec<LidarPoint>) -> Self {
        Self { points, captured_at: SystemTime::now(), duration: 0.0, viewpoints: Viewpoints::Unknown }
    }

    pub fn len(&self) -> usize {
        self.points.len()
    }
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }
    pub fn bounds(&self) -> Option<BoundingBox> {
        BoundingBox::of(&self.points)
    }
}

/// Which scalar drives the false-colour ramp.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[repr(u32)]
pub enum ColorField {
    #[default]
    Height = 0,
    Distance = 1,
    Intensity = 2,
}

impl ColorField {
    pub const ALL: [ColorField; 3] = [ColorField::Height, ColorField::Distance, ColorField::Intensity];

    pub fn title(self) -> &'static str {
        match self {
            ColorField::Height => "Height (Z)",
            ColorField::Distance => "Distance",
            ColorField::Intensity => "Intensity",
        }
    }

    #[inline]
    pub fn value(self, p: &LidarPoint) -> f32 {
        match self {
            ColorField::Height => p.z,
            ColorField::Distance => p.distance(),
            ColorField::Intensity => p.intensity,
        }
    }
}

/// Robust (percentile-clipped) value range of a field, estimated from a sample so it stays
/// cheap on clouds with millions of points. Returns `(lo, hi)` with `hi > lo`.
pub fn value_range(
    field: ColorField,
    points: &[LidarPoint],
    lower_percentile: f64,
    upper_percentile: f64,
    sample_size: usize,
) -> (f32, f32) {
    if points.is_empty() {
        return (0.0, 1.0);
    }
    let stride = (points.len() / sample_size.max(1)).max(1);
    let mut values: Vec<f32> =
        points.iter().step_by(stride).map(|p| field.value(p)).filter(|v| v.is_finite()).collect();
    if values.is_empty() {
        return (0.0, 1.0);
    }
    values.sort_unstable_by(f32::total_cmp);
    let last = (values.len() - 1) as f64;
    let lo = values[(last * lower_percentile) as usize];
    let mut hi = values[(last * upper_percentile) as usize];
    if hi <= lo {
        hi = lo + 1e-3;
    }
    (lo, hi)
}

/// Colour ranges for every field, as the viewer uses them: 2nd–98th percentile, with
/// intensity anchored at 0.
pub fn color_ranges(points: &[LidarPoint]) -> [(f32, f32); 3] {
    let mut out = [(0.0, 1.0); 3];
    for field in ColorField::ALL {
        out[field as usize] = value_range(field, points, 0.02, 0.98, 20_000);
    }
    if !points.is_empty() {
        out[ColorField::Intensity as usize] = (0.0, out[ColorField::Intensity as usize].1.max(1.0));
    }
    out
}
