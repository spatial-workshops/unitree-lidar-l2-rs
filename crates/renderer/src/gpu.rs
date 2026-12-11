//! wgpu state: surface, pipelines and GPU buffers for points, grid, axes and the sensor path.

use bytemuck::{cast_slice, Pod, Zeroable};
use glam::{Mat4, Vec3};
use lidar_kit::LidarPoint;
use std::borrow::Cow;
use std::sync::Arc;
use winit::dpi::PhysicalSize;
use winit::event_loop::OwnedDisplayHandle;
use winit::window::Window;

const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// Background colour, written as-is (non-sRGB target), matching the original viewer.
const BACKGROUND: wgpu::Color = wgpu::Color { r: 0.06, g: 0.06, b: 0.08, a: 1.0 };
const POINT_STRIDE: u64 = std::mem::size_of::<LidarPoint>() as u64;
/// Upper bound for one point buffer; larger clouds are split into chunks.
const MAX_CHUNK_BYTES: u64 = 256 << 20;

#[derive(Pod, Zeroable, Clone, Copy)]
#[repr(C)]
pub struct Uniforms {
    pub mvp: [f32; 16], // column-major
    pub viewport: [f32; 2],
    pub point_size: f32,
    pub color_field: u32,
    pub range: [f32; 2],
    pub _pad: [f32; 2],
}

#[derive(Pod, Zeroable, Clone, Copy)]
#[repr(C)]
pub struct LineVertex {
    pub position: [f32; 3],
    pub color: [f32; 4],
}

impl LineVertex {
    pub fn new(p: Vec3, color: [f32; 4]) -> Self {
        Self { position: p.to_array(), color }
    }
}

/// A point cloud on the GPU, split into buffers of at most `MAX_CHUNK_BYTES`.
struct PointChunks {
    buffers: Vec<(wgpu::Buffer, u32)>,
    count: usize,
}

pub struct Gpu {
    instance: wgpu::Instance,
    window: Arc<Window>,
    device: wgpu::Device,
    queue: wgpu::Queue,
    pub size: PhysicalSize<u32>,
    surface: wgpu::Surface<'static>,
    surface_format: wgpu::TextureFormat,
    /// Non-sRGB view of the surface: colours (Turbo, grid alpha) are already display-encoded.
    view_format: wgpu::TextureFormat,
    depth_view: wgpu::TextureView,
    pub adapter_name: String,
    pub backend: String,

    uniform_buffer: wgpu::Buffer,
    bind_group_point: wgpu::BindGroup,
    bind_group_line: wgpu::BindGroup,
    pipeline_point: wgpu::RenderPipeline,
    pipeline_line: wgpu::RenderPipeline,

    quad_buffer: wgpu::Buffer,
    grid_buffer: wgpu::Buffer,
    grid_vertex_count: u32,
    axes_buffer: wgpu::Buffer,
    axes_vertex_count: u32,
    path_buffer: Option<(wgpu::Buffer, u32)>,

    static_points: Option<PointChunks>,
    live_buffer: Option<(wgpu::Buffer, usize)>, // buffer, capacity in points
    live_count: usize,
    /// Which set of points to draw.
    pub showing_live: bool,
    max_chunk_points: usize,
}

pub struct DrawParams {
    pub mvp: Mat4,
    pub point_size_px: f32,
    pub color_field: u32,
    pub range: (f32, f32),
    pub show_grid: bool,
    pub show_axes: bool,
    pub show_path: bool,
    /// Draw only this many points of the static cloud (level of detail while interacting).
    pub point_budget: Option<usize>,
}

impl Gpu {
    pub async fn new(display: OwnedDisplayHandle, window: Arc<Window>) -> Result<Gpu, String> {
        let instance =
            wgpu::Instance::new(wgpu::InstanceDescriptor::new_with_display_handle_from_env(Box::new(display)));
        let surface = instance.create_surface(window.clone()).map_err(|e| format!("cannot create surface: {e}"))?;
        let adapter = instance
            .request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::HighPerformance,
                compatible_surface: Some(&surface),
                force_fallback_adapter: false,
                ..Default::default()
            })
            .await
            .map_err(|e| format!("no suitable GPU adapter: {e}"))?;
        let info = adapter.get_info();
        log::info!("adapter: {} | backend: {:?}", info.name, info.backend);

        // Ask for what the adapter can do, so big point buffers are allowed where possible.
        let limits = adapter.limits();
        let (device, queue) = adapter
            .request_device(&wgpu::DeviceDescriptor { required_limits: limits.clone(), ..Default::default() })
            .await
            .map_err(|e| format!("failed to request device: {e}"))?;
        let max_buffer = device.limits().max_buffer_size.min(MAX_CHUNK_BYTES);
        let max_chunk_points = (max_buffer / POINT_STRIDE) as usize;
        log::info!("max buffer size: {} MiB", device.limits().max_buffer_size >> 20);

        let size = window.inner_size();
        let caps = surface.get_capabilities(&adapter);
        // Prefer a plain 8-bit format; its sRGB / non-sRGB twin is used for the view.
        let surface_format = caps
            .formats
            .iter()
            .copied()
            .find(|f| {
                matches!(f.remove_srgb_suffix(), wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Rgba8Unorm)
            })
            .unwrap_or(caps.formats[0]);
        let view_format = surface_format.remove_srgb_suffix();

        let depth_view = create_depth_view(&device, size.width, size.height);

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("shaders"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(include_str!("shader.wgsl"))),
        });

        let uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("uniforms"),
            size: std::mem::size_of::<Uniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let quad: [f32; 12] = [-1.0, -1.0, 1.0, -1.0, 1.0, 1.0, -1.0, -1.0, 1.0, 1.0, -1.0, 1.0];
        let quad_buffer = upload(&device, &queue, "quad", cast_slice(&quad));
        let grid = grid_vertices(10, 1.0);
        let grid_buffer = upload(&device, &queue, "grid", cast_slice(&grid));
        let axes = axes_vertices(1.0);
        let axes_buffer = upload(&device, &queue, "axes", cast_slice(&axes));

        let quad_layout = wgpu::VertexBufferLayout {
            array_stride: 8,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &wgpu::vertex_attr_array![0 => Float32x2],
        };
        let instance_layout = wgpu::VertexBufferLayout {
            array_stride: POINT_STRIDE,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &wgpu::vertex_attr_array![1 => Float32x4],
        };
        let line_layout = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<LineVertex>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x4],
        };

        let depth_stencil = || {
            Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::Less),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            })
        };

        let pipeline_point = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("points"),
            layout: None,
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_point"),
                compilation_options: Default::default(),
                buffers: &[Some(quad_layout), Some(instance_layout)],
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: depth_stencil(),
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_point"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: view_format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });

        let pipeline_line = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("lines"),
            layout: None,
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_line"),
                compilation_options: Default::default(),
                buffers: &[Some(line_layout)],
            },
            primitive: wgpu::PrimitiveState { topology: wgpu::PrimitiveTopology::LineList, ..Default::default() },
            depth_stencil: depth_stencil(),
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_line"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: view_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });

        // Each pipeline was created with a default bind-group layout, so each gets its own
        // bind group wrapping the same uniform buffer.
        let bind_group = |pipeline: &wgpu::RenderPipeline, label| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(label),
                layout: &pipeline.get_bind_group_layout(0),
                entries: &[wgpu::BindGroupEntry { binding: 0, resource: uniform_buffer.as_entire_binding() }],
            })
        };
        let bind_group_point = bind_group(&pipeline_point, "uniforms (points)");
        let bind_group_line = bind_group(&pipeline_line, "uniforms (lines)");

        let gpu = Gpu {
            instance,
            window,
            device,
            queue,
            size,
            surface,
            surface_format,
            view_format,
            depth_view,
            adapter_name: info.name,
            backend: format!("{:?}", info.backend),
            uniform_buffer,
            bind_group_point,
            bind_group_line,
            pipeline_point,
            pipeline_line,
            quad_buffer,
            grid_buffer,
            grid_vertex_count: grid.len() as u32,
            axes_buffer,
            axes_vertex_count: axes.len() as u32,
            path_buffer: None,
            static_points: None,
            live_buffer: None,
            live_count: 0,
            showing_live: false,
            max_chunk_points,
        };
        gpu.configure_surface();
        Ok(gpu)
    }

    fn configure_surface(&self) {
        if self.size.width == 0 || self.size.height == 0 {
            return;
        }
        let config = wgpu::SurfaceConfiguration {
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            format: self.surface_format,
            color_space: wgpu::SurfaceColorSpace::Auto,
            view_formats: vec![self.view_format],
            alpha_mode: wgpu::CompositeAlphaMode::Auto,
            width: self.size.width,
            height: self.size.height,
            desired_maximum_frame_latency: 2,
            present_mode: wgpu::PresentMode::AutoVsync,
        };
        self.surface.configure(&self.device, &config);
    }

    pub fn resize(&mut self, size: PhysicalSize<u32>) {
        self.size = size;
        if size.width > 0 && size.height > 0 {
            self.depth_view = create_depth_view(&self.device, size.width, size.height);
        }
        self.configure_surface();
    }

    /// Replaces the static cloud (scan / file / demo).
    pub fn set_static_points(&mut self, points: &[LidarPoint]) {
        if points.is_empty() {
            self.static_points = None;
            return;
        }
        let buffers = points
            .chunks(self.max_chunk_points.max(1))
            .map(|chunk| (upload(&self.device, &self.queue, "points", cast_slice(chunk)), chunk.len() as u32))
            .collect();
        self.static_points = Some(PointChunks { buffers, count: points.len() });
    }

    /// Copies the live window into a reusable buffer (queue.write_buffer stages the copy, so
    /// frames still in flight are unaffected).
    pub fn set_live_points(&mut self, points: &[LidarPoint], capacity: usize) {
        let capacity = capacity.max(points.len()).max(1);
        if self.live_buffer.as_ref().is_none_or(|(_, cap)| *cap < capacity) {
            let buffer = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("live points"),
                size: capacity as u64 * POINT_STRIDE,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            self.live_buffer = Some((buffer, capacity));
        }
        if let Some((buffer, _)) = &self.live_buffer {
            if !points.is_empty() {
                self.queue.write_buffer(buffer, 0, cast_slice(points));
            }
        }
        self.live_count = points.len();
    }

    pub fn set_path(&mut self, path: &[Vec3]) {
        if path.is_empty() {
            self.path_buffer = None;
            return;
        }
        let color = [1.0, 0.85, 0.1, 1.0];
        let mut verts = Vec::with_capacity(path.len() * 2 + 6);
        for w in path.windows(2) {
            verts.push(LineVertex::new(w[0], color));
            verts.push(LineVertex::new(w[1], color));
        }
        // Small cross at the current sensor position.
        let p = *path.last().unwrap();
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            verts.push(LineVertex::new(p - axis * 0.1, [1.0; 4]));
            verts.push(LineVertex::new(p + axis * 0.1, [1.0; 4]));
        }
        let buffer = upload(&self.device, &self.queue, "path", cast_slice(&verts));
        self.path_buffer = Some((buffer, verts.len() as u32));
    }

    pub fn static_count(&self) -> usize {
        self.static_points.as_ref().map_or(0, |p| p.count)
    }

    pub fn render(&mut self, params: &DrawParams) {
        if self.size.width == 0 || self.size.height == 0 {
            return;
        }
        let surface_texture = match self.surface.get_current_texture() {
            wgpu::CurrentSurfaceTexture::Success(texture) => texture,
            wgpu::CurrentSurfaceTexture::Occluded | wgpu::CurrentSurfaceTexture::Timeout => return,
            wgpu::CurrentSurfaceTexture::Suboptimal(texture) => {
                drop(texture);
                self.configure_surface();
                self.window.request_redraw();
                return;
            }
            wgpu::CurrentSurfaceTexture::Outdated => {
                self.configure_surface();
                self.window.request_redraw();
                return;
            }
            wgpu::CurrentSurfaceTexture::Validation => {
                log::error!("surface validation error");
                return;
            }
            wgpu::CurrentSurfaceTexture::Lost => {
                match self.instance.create_surface(self.window.clone()) {
                    Ok(surface) => self.surface = surface,
                    Err(e) => log::error!("failed to recreate surface: {e}"),
                }
                self.configure_surface();
                self.window.request_redraw();
                return;
            }
        };

        let view = surface_texture
            .texture
            .create_view(&wgpu::TextureViewDescriptor { format: Some(self.view_format), ..Default::default() });

        let uniforms = Uniforms {
            mvp: params.mvp.to_cols_array(),
            viewport: [self.size.width as f32, self.size.height as f32],
            point_size: params.point_size_px,
            color_field: params.color_field,
            range: [params.range.0, params.range.1],
            _pad: [0.0; 2],
        };
        self.queue.write_buffer(&self.uniform_buffer, 0, cast_slice(&[uniforms]));

        let mut encoder = self.device.create_command_encoder(&Default::default());
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("main"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations { load: wgpu::LoadOp::Clear(BACKGROUND), store: wgpu::StoreOp::Store },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.depth_view,
                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Store }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });

            // Points (instanced billboards, depth-tested — no sorting needed).
            pass.set_pipeline(&self.pipeline_point);
            pass.set_bind_group(0, &self.bind_group_point, &[]);
            pass.set_vertex_buffer(0, self.quad_buffer.slice(..));
            if self.showing_live {
                if let Some((buffer, _)) = &self.live_buffer {
                    if self.live_count > 0 {
                        pass.set_vertex_buffer(1, buffer.slice(..self.live_count as u64 * POINT_STRIDE));
                        pass.draw(0..6, 0..self.live_count as u32);
                    }
                }
            } else if let Some(points) = &self.static_points {
                let mut remaining = params.point_budget.unwrap_or(usize::MAX).min(points.count);
                for (buffer, count) in &points.buffers {
                    if remaining == 0 {
                        break;
                    }
                    let n = (*count as usize).min(remaining);
                    remaining -= n;
                    pass.set_vertex_buffer(1, buffer.slice(..));
                    pass.draw(0..6, 0..n as u32);
                }
            }

            // Axes, sensor path, then grid (alpha-blended line lists). The grid goes last so its
            // centre lines lose the equal-depth test against the axes instead of z-fighting.
            pass.set_pipeline(&self.pipeline_line);
            pass.set_bind_group(0, &self.bind_group_line, &[]);
            if params.show_axes {
                pass.set_vertex_buffer(0, self.axes_buffer.slice(..));
                pass.draw(0..self.axes_vertex_count, 0..1);
            }
            if params.show_path {
                if let Some((buffer, count)) = &self.path_buffer {
                    pass.set_vertex_buffer(0, buffer.slice(..));
                    pass.draw(0..*count, 0..1);
                }
            }
            if params.show_grid {
                pass.set_vertex_buffer(0, self.grid_buffer.slice(..));
                pass.draw(0..self.grid_vertex_count, 0..1);
            }
        }

        self.queue.submit([encoder.finish()]);
        self.window.pre_present_notify();
        self.queue.present(surface_texture);
    }
}

fn upload(device: &wgpu::Device, queue: &wgpu::Queue, label: &str, bytes: &[u8]) -> wgpu::Buffer {
    let buffer = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size: (bytes.len() as u64).max(4),
        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    queue.write_buffer(&buffer, 0, bytes);
    buffer
}

fn create_depth_view(device: &wgpu::Device, width: u32, height: u32) -> wgpu::TextureView {
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("depth"),
        size: wgpu::Extent3d { width: width.max(1), height: height.max(1), depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: DEPTH_FORMAT,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
        texture_binding_view_dimension: None,
    });
    texture.create_view(&wgpu::TextureViewDescriptor::default())
}

/// 1 m grid on the z = 0 plane (Z-up world), with the centre lines a little brighter.
fn grid_vertices(half_extent: i32, spacing: f32) -> Vec<LineVertex> {
    let mut v = Vec::new();
    let e = half_extent as f32 * spacing;
    for i in -half_extent..=half_extent {
        let s = i as f32 * spacing;
        let alpha = if i == 0 { 0.35 } else { 0.15 };
        let c = [0.7, 0.7, 0.75, alpha];
        v.push(LineVertex::new(Vec3::new(-e, s, 0.0), c));
        v.push(LineVertex::new(Vec3::new(e, s, 0.0), c));
        v.push(LineVertex::new(Vec3::new(s, -e, 0.0), c));
        v.push(LineVertex::new(Vec3::new(s, e, 0.0), c));
    }
    v
}

/// X red, Y green, Z blue.
fn axes_vertices(length: f32) -> Vec<LineVertex> {
    let axes = [(Vec3::X, [1.0, 0.25, 0.25, 1.0]), (Vec3::Y, [0.3, 1.0, 0.3, 1.0]), (Vec3::Z, [0.3, 0.5, 1.0, 1.0])];
    axes.iter().flat_map(|(dir, c)| [LineVertex::new(Vec3::ZERO, *c), LineVertex::new(*dir * length, *c)]).collect()
}
