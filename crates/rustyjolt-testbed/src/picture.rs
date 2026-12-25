// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
use crate::Drawing;
use crate::drawing::{Mesh, with_shadow};
use rustyjolt_debug::{CullMode, DrawMode, Triangle};
use rustyjolt_math::{Color, Mat44, RVec3, Vec3, Vec4, degrees_to_radians, tan};
use rustyjolt_samples::CameraState;
use std::collections::BTreeMap;
use wgpu::util::{BufferInitDescriptor, DeviceExt};
use wgpu::*;

const DEPTH: TextureFormat = TextureFormat::Depth32Float;
const SHADOW_MAP_SIZE: u32 = 4096;
/// The four matrices of the vertex shaders, and the two positions of the pixel shader
const CONSTANTS: [u64; 2] = [256, 32];

/// The color where nothing is.
pub const BACKGROUND: [f64; 3] = [0.098, 0.098, 0.439];

/// The characters from the space to `~`. 8 lines have 16 characters, each with 5 dots in a line and 1 dot of space.
const FONT: &[u8; 48 * 96] = include_bytes!("font.txt");

/// The left upper corners of the dots of a text, where a line has the height 1 and a dot `DOT`.
fn dots(text: &str) -> impl Iterator<Item = [f32; 2]> {
    let chars = text.lines().enumerate().flat_map(|(line, text)| text.chars().enumerate().map(move |c| (line, c)));
    chars.flat_map(|(line, (column, c))| {
        let glyph = if (' '..='~').contains(&c) { c } else { '?' } as usize - 32;
        let dots = (0..8).flat_map(|y| (0..5).map(move |x| (x, y)));
        dots.filter(move |(x, y)| FONT[96 * (glyph / 16 * 8 + y) + glyph % 16 * 6 + x] == b'#')
            .map(move |(x, y)| [(6 * column + x) as f32 * DOT[0], (8 * line + y) as f32 * -DOT[1]])
    })
}

const DOT: [f32; 2] = [0.1, 0.125];

/// How a group of triangles is drawn.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Kind {
    Front,
    Back,
    Wireframe,
}

/// The pipelines of the triangles for the shadow map and for the picture.
struct TrianglePipelines {
    shadow: RenderPipeline,
    picture: RenderPipeline,
}

/// Draws a [`Drawing`] with the shaders of the C++ samples. C++: `Renderer` and `DebugRendererImp`. Other than in C++,
/// nothing is transparent, and a text shows `?` for a character that is not ASCII.
pub struct Picture {
    /// The graphics device.
    pub device: Device,
    /// The commands for `device`.
    pub queue: Queue,
    lines: RenderPipeline,
    texts: RenderPipeline,
    triangles: [TrianglePipelines; 3],
    constants: Buffer,
    constants_group: BindGroup,
    shadow_map: TextureView,
    shadow_group: BindGroup,
    depth: Option<Texture>,
}

fn create_depth(device: &Device, size: Extent3d, usage: TextureUsages) -> Texture {
    device.create_texture(&TextureDescriptor {
        label: None,
        size,
        mip_level_count: 1,
        sample_count: 1,
        dimension: TextureDimension::D2,
        format: DEPTH,
        usage: usage | TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
    })
}

/// The near side has depth 1 and the infinite far side 0, which is more exact than the other way round.
fn perspective(fov_y: f32, aspect: f32, near: f32) -> Mat44 {
    let height = 1.0 / tan(0.5 * fov_y);
    Mat44::new(
        Vec4::new(height / aspect, 0.0, 0.0, 0.0),
        Vec4::new(0.0, height, 0.0, 0.0),
        Vec4::new(0.0, 0.0, 0.0, -1.0),
        Vec4::new(0.0, 0.0, near, 0.0),
    )
}

fn push(bytes: &mut Vec<u8>, floats: impl IntoIterator<Item = f32>) {
    bytes.extend(floats.into_iter().flat_map(f32::to_le_bytes));
}

fn matrix(m: Mat44) -> impl Iterator<Item = f32> {
    (0..16).map(move |i| m[(i % 4, i / 4)])
}

fn vec3(v: Vec3) -> [f32; 3] {
    [v[0], v[1], v[2]]
}

fn instance(model: Mat44, color: Color) -> Vec<u8> {
    let mut bytes = Vec::new();
    push(&mut bytes, matrix(model).chain(matrix(model.get_direction_preserving_matrix())));
    bytes.extend(color.get_u32().to_le_bytes());
    bytes
}

impl Picture {
    /// For textures of one format.
    pub fn new(adapter: &Adapter, format: TextureFormat) -> Result<Self, RequestDeviceError> {
        let (device, queue) = pollster::block_on(adapter.request_device(&DeviceDescriptor {
            required_features: Features::POLYGON_MODE_LINE,
            ..Default::default()
        }))?;

        let entry = |binding, visibility, ty| BindGroupLayoutEntry { binding, visibility, ty, count: None };
        let uniform =
            BindingType::Buffer { ty: BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None };
        let layout =
            |entries: &[_]| device.create_bind_group_layout(&BindGroupLayoutDescriptor { label: None, entries });
        let constants_layout =
            layout(&[entry(0, ShaderStages::VERTEX, uniform), entry(1, ShaderStages::FRAGMENT, uniform)]);
        let depth_texture = BindingType::Texture {
            sample_type: TextureSampleType::Depth,
            view_dimension: TextureViewDimension::D2,
            multisampled: false,
        };
        let shadow_layout = layout(&[
            entry(0, ShaderStages::FRAGMENT, depth_texture),
            entry(1, ShaderStages::FRAGMENT, BindingType::Sampler(SamplerBindingType::Comparison)),
        ]);

        let group = |layout: &_, resources: [BindingResource; 2]| {
            let [a, b] = resources;
            let entries = &[BindGroupEntry { binding: 0, resource: a }, BindGroupEntry { binding: 1, resource: b }];
            device.create_bind_group(&BindGroupDescriptor { label: None, layout, entries })
        };
        let constants = device.create_buffer(&BufferDescriptor {
            label: None,
            size: CONSTANTS.iter().sum(),
            usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let part = |offset, size| {
            BindingResource::Buffer(BufferBinding { buffer: &constants, offset, size: BufferSize::new(size) })
        };
        let constants_group = group(&constants_layout, [part(0, CONSTANTS[0]), part(CONSTANTS[0], CONSTANTS[1])]);
        let size = Extent3d { width: SHADOW_MAP_SIZE, height: SHADOW_MAP_SIZE, depth_or_array_layers: 1 };
        let shadow_map = create_depth(&device, size, TextureUsages::TEXTURE_BINDING).create_view(&Default::default());
        let sampler = device
            .create_sampler(&SamplerDescriptor { compare: Some(CompareFunction::GreaterEqual), ..Default::default() });
        let shadow_group =
            group(&shadow_layout, [BindingResource::TextureView(&shadow_map), BindingResource::Sampler(&sampler)]);

        macro_rules! shader {
            ($name:literal) => {
                device.create_shader_module(include_wgsl!(concat!(
                    "../../../third_party/JoltPhysics/Assets/Shaders/WGPU/",
                    $name,
                    ".wgsl"
                )))
            };
        }
        let (line_vertex, line_pixel) = (shader!("LineVertexShader"), shader!("LinePixelShader"));
        let (triangle_vertex, triangle_pixel) = (shader!("TriangleVertexShader"), shader!("TrianglePixelShader"));
        let depth_vertex = shader!("TriangleDepthVertexShader");

        let color = [Some(format.into())];
        let pipeline = |vertex, buffers: &[_], pixel: Option<&ShaderModule>, primitive, depth_compare| {
            let groups = [Some(&constants_layout), Some(&shadow_layout)];
            let layout = device.create_pipeline_layout(&PipelineLayoutDescriptor {
                bind_group_layouts: if pixel.is_some() { &groups } else { &groups[..1] },
                ..Default::default()
            });
            device.create_render_pipeline(&RenderPipelineDescriptor {
                label: None,
                layout: Some(&layout),
                vertex: VertexState {
                    module: vertex,
                    entry_point: None,
                    compilation_options: Default::default(),
                    buffers,
                },
                primitive,
                depth_stencil: Some(DepthStencilState {
                    format: DEPTH,
                    depth_write_enabled: Some(true),
                    depth_compare: Some(depth_compare),
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: Default::default(),
                fragment: pixel.map(|module| FragmentState {
                    module,
                    entry_point: None,
                    compilation_options: Default::default(),
                    targets: &color,
                }),
                multiview_mask: None,
                cache: None,
            })
        };

        let line_attributes = vertex_attr_array![0 => Float32x3, 1 => Unorm8x4];
        let line_buffer =
            VertexBufferLayout { array_stride: 16, step_mode: VertexStepMode::Vertex, attributes: &line_attributes };
        let [lines, texts] = [
            (PrimitiveTopology::LineList, CompareFunction::GreaterEqual),
            (PrimitiveTopology::TriangleList, CompareFunction::Always), // Nothing hides a text
        ]
        .map(|(topology, depth_compare)| {
            let primitive = PrimitiveState { topology, ..Default::default() };
            pipeline(&line_vertex, &[Some(line_buffer.clone())], Some(&line_pixel), primitive, depth_compare)
        });

        let vertex = vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x2, 3 => Unorm8x4];
        let instance = vertex_attr_array![4 => Float32x4, 5 => Float32x4, 6 => Float32x4, 7 => Float32x4,
            8 => Float32x4, 9 => Float32x4, 10 => Float32x4, 11 => Float32x4, 12 => Unorm8x4];
        let triangle_buffers = [
            Some(VertexBufferLayout { array_stride: 36, step_mode: VertexStepMode::Vertex, attributes: &vertex }),
            Some(VertexBufferLayout { array_stride: 132, step_mode: VertexStepMode::Instance, attributes: &instance }),
        ];
        // The shadow is that of the other side, so that a side in the light has no shadow of its own
        let triangles = [
            (Some(Face::Back), Some(Face::Front), PolygonMode::Fill),
            (Some(Face::Front), Some(Face::Back), PolygonMode::Fill),
            (None, None, PolygonMode::Line),
        ]
        .map(|(cull_mode, shadow_cull_mode, polygon_mode)| {
            let primitive = PrimitiveState { cull_mode, polygon_mode, ..Default::default() };
            let shadow = PrimitiveState { cull_mode: shadow_cull_mode, ..primitive };
            TrianglePipelines {
                shadow: pipeline(&depth_vertex, &triangle_buffers, None, shadow, CompareFunction::GreaterEqual),
                picture: pipeline(
                    &triangle_vertex,
                    &triangle_buffers,
                    Some(&triangle_pixel),
                    primitive,
                    CompareFunction::GreaterEqual,
                ),
            }
        });
        Ok(Self {
            device,
            queue,
            lines,
            texts,
            triangles,
            constants,
            constants_group,
            shadow_map,
            shadow_group,
            depth: None,
        })
    }

    /// Draws `drawing` as `camera` sees it. The light looks at `center`, from a distance that grows with `world_scale`.
    pub fn draw(&mut self, target: &Texture, drawing: &Drawing, camera: &CameraState, center: RVec3, world_scale: f32) {
        let (device, size) = (&self.device, target.size());
        let depth = self.depth.take().filter(|depth| depth.size() == size);
        let depth = depth.unwrap_or_else(|| create_depth(device, size, TextureUsages::empty()));

        // The camera is the origin, so that a scene far from the origin of the world is exact
        let relative = |position: RVec3| Vec3::from(position - camera.pos);
        let light_target = relative(center);
        let light = light_target + world_scale * Vec3::replicate(250.0);
        let mut constants = Vec::new();
        for m in [
            Mat44::look_at(Vec3::zero(), camera.forward, camera.up),
            perspective(camera.fov_y, size.width as f32 / size.height as f32, 0.01 * world_scale),
            Mat44::look_at(light, light_target, Vec3::axis_y()),
            perspective(degrees_to_radians(20.0), 1.0, 1.0),
        ] {
            push(&mut constants, matrix(m));
        }
        push(&mut constants, [0.0; 4].into_iter().chain(vec3(light)).chain([0.0]));
        self.queue.write_buffer(&self.constants, 0, &constants);

        // The instances of each mesh are drawn together
        let frame = drawing.frame();
        let mut groups = BTreeMap::<_, (&Mesh, Vec<u8>)>::new();
        let triangles = frame.triangles.iter().map(|(vertices, color)| {
            let [v1, v2, v3] = vertices.map(relative);
            Triangle::new(v1, v2, v3, *color)
        });
        let triangles = Mesh::new(triangles.collect::<Vec<_>>().iter().flat_map(|triangle| &triangle.v));
        groups.insert((Kind::Front, u64::MAX, 0), (&triangles, instance(Mat44::identity(), Color::WHITE)));
        for (geometry, shape) in &frame.geometries {
            let mut bounds = geometry.world_space_bounds;
            bounds.translate_r(-camera.pos);
            let Some(lod) = shape.get_lod(Vec3::zero(), &bounds, geometry.lod_scale_sq) else { continue };
            let Some(mesh) = lod.batch.downcast_ref::<Mesh>() else { continue };
            let model = geometry.model_matrix.post_translated(-camera.pos).to_mat44();
            let bytes = instance(model, with_shadow(geometry.model_color, geometry.cast_shadow));
            let kinds: &[_] = match (geometry.draw_mode, geometry.cull_mode) {
                (DrawMode::Wireframe, _) => &[Kind::Wireframe],
                (_, CullMode::CullBackFace) => &[Kind::Front],
                (_, CullMode::CullFrontFace) => &[Kind::Back],
                (_, CullMode::Off) => &[Kind::Front, Kind::Back],
            };
            for kind in kinds {
                let key = (*kind, shape.id(), lod.distance.to_bits());
                groups.entry(key).or_insert_with(|| (mesh, Vec::new())).1.extend(&bytes);
            }
        }
        let vertex_buffer = |contents: &[u8]| {
            let usage = BufferUsages::VERTEX;
            device.create_buffer_init(&BufferInitDescriptor { label: None, contents, usage })
        };
        let groups: Vec<_> = groups
            .iter()
            .map(|((kind, ..), (mesh, instances))| (*kind, mesh.buffer(device), vertex_buffer(instances)))
            .filter(|(_, vertices, _)| vertices.size() > 0) // `slice` panics for an empty buffer
            .collect();
        let draw_triangles = |pass: &mut RenderPass, pipeline: fn(&TrianglePipelines) -> &RenderPipeline| {
            for (kind, vertices, instances) in &groups {
                pass.set_pipeline(pipeline(&self.triangles[*kind as usize]));
                pass.set_vertex_buffer(0, vertices.slice(..));
                pass.set_vertex_buffer(1, instances.slice(..));
                pass.draw(0..(vertices.size() / 36) as u32, 0..(instances.size() / 132) as u32);
            }
        };
        let mut lines = Vec::new();
        let corner = |bytes: &mut Vec<u8>, position, color: Color| {
            push(bytes, vec3(position));
            bytes.extend(color.get_u32().to_le_bytes());
        };
        for (ends, color) in &frame.lines {
            ends.iter().for_each(|end| corner(&mut lines, relative(*end), *color));
        }
        // A text faces the camera
        let right = camera.forward.cross(camera.up).normalized();
        let up = right.cross(camera.forward);
        let mut texts = Vec::new();
        for (position, text, color, height) in &frame.texts {
            for [x, y] in dots(text) {
                for [i, j] in [[0.0, 0.0], [0.0, 1.0], [1.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]] {
                    let offset = (x + i * DOT[0]) * right + (y - j * DOT[1]) * up;
                    corner(&mut texts, relative(*position) + *height * offset, *color);
                }
            }
        }

        let depth_attachment = |view, store| {
            let depth_ops = Some(Operations { load: LoadOp::Clear(0.0), store });
            Some(RenderPassDepthStencilAttachment { view, depth_ops, stencil_ops: None })
        };
        let mut encoder = device.create_command_encoder(&Default::default());
        let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
            depth_stencil_attachment: depth_attachment(&self.shadow_map, StoreOp::Store),
            ..Default::default()
        });
        pass.set_bind_group(0, &self.constants_group, &[]);
        draw_triangles(&mut pass, |pipelines| &pipelines.shadow);
        drop(pass);

        let [r, g, b] = BACKGROUND;
        let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
            color_attachments: &[Some(RenderPassColorAttachment {
                view: &target.create_view(&Default::default()),
                depth_slice: None,
                resolve_target: None,
                ops: Operations { load: LoadOp::Clear(wgpu::Color { r, g, b, a: 1.0 }), store: StoreOp::Store },
            })],
            depth_stencil_attachment: depth_attachment(&depth.create_view(&Default::default()), StoreOp::Discard),
            ..Default::default()
        });
        pass.set_bind_group(0, &self.constants_group, &[]);
        pass.set_bind_group(1, &self.shadow_group, &[]);
        let draw_vertices = |pass: &mut RenderPass, pipeline, vertices: &[u8]| {
            if !vertices.is_empty() {
                pass.set_pipeline(pipeline);
                pass.set_vertex_buffer(0, vertex_buffer(vertices).slice(..));
                pass.draw(0..(vertices.len() / 16) as u32, 0..1);
            }
        };
        // In this order a triangle hides a line at the same depth
        draw_vertices(&mut pass, &self.lines, &lines);
        draw_triangles(&mut pass, |pipelines| &pipelines.picture);
        draw_vertices(&mut pass, &self.texts, &texts);
        drop(pass);
        self.queue.submit([encoder.finish()]);
        self.depth = Some(depth);
    }
}
