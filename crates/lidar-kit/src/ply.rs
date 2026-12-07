//! Reading and writing point clouds as PLY files (readable by CloudCompare, MeshLab,
//! Open3D, Blender, …).

use crate::cloud::{LidarPoint, PointCloud};
use chrono::{DateTime, Utc};
use std::io::Write;
use std::path::Path;
use std::time::SystemTime;

#[derive(Debug, thiserror::Error)]
pub enum PlyError {
    #[error("The file is not a PLY file.")]
    NotPly,
    #[error("Unsupported PLY file: {0}")]
    Unsupported(String),
    #[error("The PLY file ended unexpectedly.")]
    Truncated,
    #[error(transparent)]
    Io(#[from] std::io::Error),
}

/// Writes a binary little-endian PLY with float x, y, z, intensity per vertex.
pub fn write(cloud: &PointCloud, path: &Path) -> Result<(), PlyError> {
    write_points(&cloud.points, cloud.captured_at, cloud.duration, path)
}

/// Like [`write`], for points held elsewhere (avoids copying big clouds).
pub fn write_points(
    points: &[LidarPoint],
    captured_at: SystemTime,
    duration: f64,
    path: &Path,
) -> Result<(), PlyError> {
    let captured: DateTime<Utc> = captured_at.into();
    let header = format!(
        "ply\n\
         format binary_little_endian 1.0\n\
         comment Captured with L2 Viewer (Unitree L2 4D LiDAR)\n\
         comment captured_at {}\n\
         comment duration_seconds {}\n\
         element vertex {}\n\
         property float x\n\
         property float y\n\
         property float z\n\
         property float intensity\n\
         end_header\n",
        captured.to_rfc3339_opts(chrono::SecondsFormat::Secs, true),
        duration,
        points.len()
    );
    let mut data = Vec::with_capacity(header.len() + points.len() * 16);
    data.extend_from_slice(header.as_bytes());
    if cfg!(target_endian = "little") {
        data.extend_from_slice(bytemuck::cast_slice(points));
    } else {
        for p in points {
            for v in [p.x, p.y, p.z, p.intensity] {
                data.extend_from_slice(&v.to_le_bytes());
            }
        }
    }
    write_atomically(path, &data)?;
    Ok(())
}

/// Writes `data` to a temporary file next to `path`, then renames it into place.
pub fn write_atomically(path: &Path, data: &[u8]) -> std::io::Result<()> {
    let file_name = path.file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
    let tmp = path.with_file_name(format!(".{file_name}.tmp-{}", std::process::id()));
    let result = (|| {
        let mut f = std::fs::File::create(&tmp)?;
        f.write_all(data)?;
        f.sync_all()?;
        std::fs::rename(&tmp, path)
    })();
    if result.is_err() {
        let _ = std::fs::remove_file(&tmp);
    }
    result
}

#[derive(Clone, Copy, PartialEq)]
enum Format {
    Ascii,
    BinaryLe,
}

/// Reads x, y, z (and intensity / scalar_intensity / reflectivity if present) from ASCII or
/// binary little-endian PLY files.
pub fn read(path: &Path) -> Result<PointCloud, PlyError> {
    let data = std::fs::read(path)?;
    read_bytes(&data)
}

pub fn read_bytes(data: &[u8]) -> Result<PointCloud, PlyError> {
    const END: &[u8] = b"end_header";
    let header_end = data.windows(END.len()).position(|w| w == END).ok_or(PlyError::NotPly)?;
    let mut body_start = header_end + END.len();
    // Skip the line terminator after end_header.
    while body_start < data.len() && (data[body_start] == b'\r' || data[body_start] == b'\n') {
        body_start += 1;
        if data[body_start - 1] == b'\n' {
            break;
        }
    }
    let header = String::from_utf8_lossy(&data[..header_end]);
    let lines: Vec<&str> = header.lines().map(str::trim).filter(|l| !l.is_empty()).collect();
    if lines.first() != Some(&"ply") {
        return Err(PlyError::NotPly);
    }

    let mut format = None;
    let mut vertex_count = 0usize;
    let mut in_vertex = false;
    let mut seen_vertex = false;
    let mut properties: Vec<(String, String)> = Vec::new(); // (name, type)

    for line in &lines {
        let parts: Vec<&str> = line.split_whitespace().collect();
        let Some(&keyword) = parts.first() else { continue };
        match keyword {
            "format" => {
                format = Some(match parts.get(1).copied() {
                    Some("ascii") => Format::Ascii,
                    Some("binary_little_endian") => Format::BinaryLe,
                    other => return Err(PlyError::Unsupported(format!("format {}", other.unwrap_or("?")))),
                })
            }
            "element" => {
                in_vertex = false;
                if parts.len() >= 3 && parts[1] == "vertex" {
                    if seen_vertex {
                        continue;
                    }
                    vertex_count = parts[2].parse().unwrap_or(0);
                    in_vertex = true;
                    seen_vertex = true;
                } else if !seen_vertex {
                    // Only elements *before* vertex would need skipping; we require vertex first.
                    return Err(PlyError::Unsupported("elements before vertex".into()));
                }
            }
            "property" if in_vertex => {
                if parts.get(1) == Some(&"list") {
                    return Err(PlyError::Unsupported("list property on vertex".into()));
                }
                if parts.len() >= 3 {
                    properties.push((parts[2].to_string(), parts[1].to_string()));
                }
            }
            _ => {}
        }
    }
    let format = format.ok_or(PlyError::NotPly)?;

    let index = |name: &str| properties.iter().position(|(n, _)| n == name);
    let (Some(ix), Some(iy), Some(iz)) = (index("x"), index("y"), index("z")) else {
        return Err(PlyError::Unsupported("vertex has no x/y/z".into()));
    };
    let ii = index("intensity").or_else(|| index("scalar_intensity")).or_else(|| index("reflectivity"));

    // Don't trust the header's count for the allocation.
    let mut points = Vec::with_capacity(vertex_count.min(data.len() / 12 + 1));
    let body = &data[body_start..];

    match format {
        Format::Ascii => {
            let text = String::from_utf8_lossy(body);
            let mut it = text.lines().filter(|l| !l.trim().is_empty());
            for _ in 0..vertex_count {
                let line = it.next().ok_or(PlyError::Truncated)?;
                let v: Vec<f32> = line.split_whitespace().filter_map(|s| s.parse().ok()).collect();
                if v.len() < properties.len() {
                    return Err(PlyError::Truncated);
                }
                points.push(LidarPoint::new(v[ix], v[iy], v[iz], ii.map(|i| v[i]).unwrap_or(0.0)));
            }
        }
        Format::BinaryLe => {
            let mut offsets = Vec::with_capacity(properties.len());
            let mut stride = 0usize;
            for (_, ty) in &properties {
                let size = type_size(ty).ok_or_else(|| PlyError::Unsupported(format!("property type {ty}")))?;
                offsets.push(stride);
                stride += size;
            }
            let needed = stride.checked_mul(vertex_count).ok_or(PlyError::Truncated)?;
            if body.len() < needed {
                return Err(PlyError::Truncated);
            }
            let value = |vertex: usize, prop: usize| -> f32 {
                read_scalar(body, vertex * stride + offsets[prop], &properties[prop].1)
            };
            for i in 0..vertex_count {
                points.push(LidarPoint::new(
                    value(i, ix),
                    value(i, iy),
                    value(i, iz),
                    ii.map(|p| value(i, p)).unwrap_or(0.0),
                ));
            }
        }
    }
    Ok(PointCloud { points, captured_at: SystemTime::now(), duration: 0.0 })
}

fn type_size(t: &str) -> Option<usize> {
    Some(match t {
        "char" | "int8" | "uchar" | "uint8" => 1,
        "short" | "int16" | "ushort" | "uint16" => 2,
        "int" | "int32" | "uint" | "uint32" | "float" | "float32" => 4,
        "double" | "float64" => 8,
        _ => return None,
    })
}

fn read_scalar(raw: &[u8], o: usize, ty: &str) -> f32 {
    let b = |n: usize| &raw[o..o + n];
    match ty {
        "char" | "int8" => raw[o] as i8 as f32,
        "uchar" | "uint8" => raw[o] as f32,
        "short" | "int16" => i16::from_le_bytes(b(2).try_into().unwrap()) as f32,
        "ushort" | "uint16" => u16::from_le_bytes(b(2).try_into().unwrap()) as f32,
        "int" | "int32" => i32::from_le_bytes(b(4).try_into().unwrap()) as f32,
        "uint" | "uint32" => u32::from_le_bytes(b(4).try_into().unwrap()) as f32,
        "float" | "float32" => f32::from_le_bytes(b(4).try_into().unwrap()),
        "double" | "float64" => f64::from_le_bytes(b(8).try_into().unwrap()) as f32,
        _ => 0.0,
    }
}
