// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_geometry::AABox;
use rustyjolt_math::{Color, Float3, Mat44, RVec3, Vec3};
use rustyjolt_physics::{AllHitCollisionCollector, BodyID, BodyInterface, EMotionType, Shape, ShapeFilterArg};
use rustyjolt_samples::{Runner, SampleContext};
use wgpu::util::{BufferInitDescriptor, DeviceExt};
use wgpu::*;

const DEPTH: TextureFormat = TextureFormat::Depth32Float;

/// The color where no body is. The value is that of the C++ samples.
pub const BACKGROUND: [f64; 3] = [0.098, 0.098, 0.439];

/// The color of a body before the light. Alpha is 0 for a body that does not move, which gets a checkerboard.
pub fn body_color(bodies: &BodyInterface, id: BodyID) -> Color {
    if bodies.get_motion_type(id) == EMotionType::Static {
        Color { a: 0, ..Color::LIGHT_GREY }
    } else {
        Color::get_distinct_color(id.get_index() as usize)
    }
}

/// The triangles of all bodies: for each corner the position relative to `origin`, and the color.
fn triangles(context: &SampleContext, origin: RVec3) -> Vec<u8> {
    let bodies = context.body_interface();
    let mut bytes = Vec::new();
    let mut corners = [Float3::default(); 3 * Shape::GET_TRIANGLES_MIN_TRIANGLES_REQUESTED];
    for id in context.system.get_bodies() {
        let Color { r, g, b, a } = body_color(&bodies, id);
        let mut leaves = AllHitCollisionCollector::default();
        bodies.get_transformed_shape(id).collect_transformed_shapes(
            &AABox::biggest(),
            &mut leaves,
            ShapeFilterArg::default(),
        );
        for leaf in &leaves.hits {
            let mut triangles = leaf.get_triangles_start(&AABox::biggest(), origin);
            loop {
                let count = triangles.get_triangles_next(corners.len() / 3, &mut corners, None);
                if count == 0 {
                    break;
                }
                for corner in &corners[..3 * count] {
                    let position = [corner.x, corner.y, corner.z].into_iter().flat_map(f32::to_le_bytes);
                    bytes.extend(position.chain([r, g, b, a]));
                }
            }
        }
    }
    bytes
}

/// Draws the bodies of a sample. It only reads the world.
pub struct Picture {
    /// The graphics device.
    pub device: Device,
    /// The commands for `device`.
    pub queue: Queue,
    pipeline: RenderPipeline,
    depth: Option<Texture>,
}

impl Picture {
    /// For textures of one format.
    pub fn new(adapter: &Adapter, format: TextureFormat) -> Result<Self, RequestDeviceError> {
        let (device, queue) = pollster::block_on(adapter.request_device(&DeviceDescriptor::default()))?;
        let shader = device.create_shader_module(include_wgsl!("picture.wgsl"));
        let pipeline = device.create_render_pipeline(&RenderPipelineDescriptor {
            label: None,
            layout: None,
            vertex: VertexState {
                module: &shader,
                entry_point: None,
                compilation_options: PipelineCompilationOptions::default(),
                buffers: &[Some(VertexBufferLayout {
                    array_stride: 16,
                    step_mode: VertexStepMode::Vertex,
                    attributes: &vertex_attr_array![0 => Float32x3, 1 => Unorm8x4],
                })],
            },
            primitive: PrimitiveState::default(),
            depth_stencil: Some(DepthStencilState {
                format: DEPTH,
                depth_write_enabled: Some(true),
                depth_compare: Some(CompareFunction::Less),
                stencil: StencilState::default(),
                bias: DepthBiasState::default(),
            }),
            multisample: MultisampleState::default(),
            fragment: Some(FragmentState {
                module: &shader,
                entry_point: None,
                compilation_options: PipelineCompilationOptions::default(),
                targets: &[Some(format.into())],
            }),
            multiview_mask: None,
            cache: None,
        });
        Ok(Self { device, queue, pipeline, depth: None })
    }

    /// Draws the world as the camera of `runner` sees it.
    pub fn draw(&mut self, target: &Texture, runner: &Runner) {
        let (device, size) = (&self.device, target.size());
        let depth = self.depth.take().filter(|depth| depth.size() == size).unwrap_or_else(|| {
            device.create_texture(&TextureDescriptor {
                label: None,
                size,
                mip_level_count: 1,
                sample_count: 1,
                dimension: TextureDimension::D2,
                format: DEPTH,
                usage: TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
            })
        });

        // The camera is the origin, so that a scene far from the origin of the world is exact
        let camera = runner.world_camera();
        let aspect = size.width as f32 / size.height as f32;
        let view_projection = Mat44::perspective(camera.fov_y, aspect, 0.1, 1000.0)
            * Mat44::look_at(Vec3::zero(), camera.forward, camera.up);
        let position = Vec3::from(camera.pos);
        let frame: Vec<u8> = (0..16)
            .map(|i| view_projection[(i % 4, i / 4)])
            .chain([position[0], position[1], position[2], 0.0])
            .flat_map(f32::to_le_bytes)
            .collect();
        let buffer =
            |contents: &[u8], usage| device.create_buffer_init(&BufferInitDescriptor { label: None, contents, usage });
        let bind_group = device.create_bind_group(&BindGroupDescriptor {
            label: None,
            layout: &self.pipeline.get_bind_group_layout(0),
            entries: &[BindGroupEntry {
                binding: 0,
                resource: buffer(&frame, BufferUsages::UNIFORM).as_entire_binding(),
            }],
        });
        let vertices = buffer(&triangles(runner.context(), camera.pos), BufferUsages::VERTEX);

        let [r, g, b] = BACKGROUND;
        let mut encoder = device.create_command_encoder(&CommandEncoderDescriptor::default());
        let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
            color_attachments: &[Some(RenderPassColorAttachment {
                view: &target.create_view(&TextureViewDescriptor::default()),
                depth_slice: None,
                resolve_target: None,
                ops: Operations { load: LoadOp::Clear(wgpu::Color { r, g, b, a: 1.0 }), store: StoreOp::Store },
            })],
            depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                view: &depth.create_view(&TextureViewDescriptor::default()),
                depth_ops: Some(Operations { load: LoadOp::Clear(1.0), store: StoreOp::Discard }),
                stencil_ops: None,
            }),
            ..Default::default()
        });
        // `slice` panics for an empty buffer: a scene without bodies
        if vertices.size() > 0 {
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, &bind_group, &[]);
            pass.set_vertex_buffer(0, vertices.slice(..));
            pass.draw(0..(vertices.size() / 16) as u32, 0..1);
        }
        drop(pass);
        self.queue.submit([encoder.finish()]);
        self.depth = Some(depth);
    }
}
