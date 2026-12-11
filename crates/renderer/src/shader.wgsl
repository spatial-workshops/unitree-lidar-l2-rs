struct Uniforms {
    mvp: mat4x4<f32>,
    viewport: vec2<f32>,
    point_size: f32,
    // 0 = height (z), 1 = distance, 2 = intensity
    color_field: u32,
    range: vec2<f32>,
    _pad: vec2<f32>,
};

@group(0) @binding(0) var<uniform> u: Uniforms;

// "Turbo" rainbow colormap (Google, Apache-2.0), polynomial approximation.
fn turbo(x_in: f32) -> vec3<f32> {
    let k_red4 = vec4<f32>(0.13572138, 4.61539260, -42.66032258, 132.13108234);
    let k_green4 = vec4<f32>(0.09140261, 2.19418839, 4.84296658, -14.18503333);
    let k_blue4 = vec4<f32>(0.10667330, 12.64194608, -60.58204836, 110.36276771);
    let k_red2 = vec2<f32>(-152.94239396, 59.28637943);
    let k_green2 = vec2<f32>(4.27729857, 2.82956604);
    let k_blue2 = vec2<f32>(-89.90310912, 27.34824973);
    let x = clamp(x_in, 0.0, 1.0);
    let v4 = vec4<f32>(1.0, x, x * x, x * x * x);
    let v2 = v4.zw * v4.z;
    return vec3<f32>(
        dot(v4, k_red4) + dot(v2, k_red2),
        dot(v4, k_green4) + dot(v2, k_green2),
        dot(v4, k_blue4) + dot(v2, k_blue2),
    );
}

// --- points: instanced screen-space billboards ---

struct PointOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) color: vec3<f32>,
    @location(1) uv: vec2<f32>,
}

@vertex
fn vs_point(
    @location(0) corner: vec2<f32>,
    // xyz in metres, w = intensity
    @location(1) point: vec4<f32>,
) -> PointOut {
    var value: f32;
    if u.color_field == 1u {
        value = length(point.xyz);
    } else if u.color_field == 2u {
        value = point.w;
    } else {
        value = point.z;
    }
    let t = (value - u.range.x) / max(u.range.y - u.range.x, 1e-6);

    var out: PointOut;
    let clip = u.mvp * vec4<f32>(point.xyz, 1.0);
    // Expand in screen space so points keep a constant pixel size regardless of depth
    // (avoids point-size limitations across backends/drivers). `corner` spans [-1, 1], so the
    // quad is `point_size` pixels across.
    let ndc_offset = corner * (vec2<f32>(u.point_size) / u.viewport) * clip.w;
    out.clip_pos = clip + vec4<f32>(ndc_offset, 0.0, 0.0);
    out.color = turbo(t);
    out.uv = corner;
    return out;
}

@fragment
fn fs_point(in: PointOut) -> @location(0) vec4<f32> {
    // Round points.
    if dot(in.uv, in.uv) > 1.0 {
        discard;
    }
    return vec4<f32>(in.color, 1.0);
}

// --- lines: grid, axes and sensor path ---

struct LineOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) color: vec4<f32>,
}

@vertex
fn vs_line(@location(0) pos: vec3<f32>, @location(1) color: vec4<f32>) -> LineOut {
    var out: LineOut;
    out.clip_pos = u.mvp * vec4<f32>(pos, 1.0);
    out.color = color;
    return out;
}

@fragment
fn fs_line(in: LineOut) -> @location(0) vec4<f32> {
    return in.color;
}
