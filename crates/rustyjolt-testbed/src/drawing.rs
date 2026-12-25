// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
use rustyjolt_core::sync::{Mutex, MutexGuard, lock};
use rustyjolt_debug::{
    Batch, CastShadow, DebugRenderer, DebugRendererBase, GeometryInstance, GeometryRef, Triangle, Vertex,
};
use rustyjolt_math::{Color, RVec3};
use std::sync::OnceLock;
use wgpu::util::{BufferInitDescriptor, DeviceExt};
use wgpu::{Buffer, BufferUsages, Device};

/// The triangles of a batch, which go to the graphics device when they are drawn for the first time.
pub(crate) struct Mesh {
    vertices: Vec<u8>,
    buffer: OnceLock<Buffer>,
}

impl Mesh {
    pub(crate) fn new<'a>(vertices: impl IntoIterator<Item = &'a Vertex>) -> Self {
        let mut bytes = Vec::new();
        for Vertex { position: p, normal: n, uv, color } in vertices {
            bytes.extend([p.x, p.y, p.z, n.x, n.y, n.z, uv.x, uv.y].into_iter().flat_map(f32::to_le_bytes));
            bytes.extend(color.get_u32().to_le_bytes());
        }
        Self { vertices: bytes, buffer: OnceLock::new() }
    }

    pub(crate) fn buffer(&self, device: &Device) -> &Buffer {
        self.buffer.get_or_init(|| {
            let (contents, usage) = (&*self.vertices, BufferUsages::VERTEX);
            device.create_buffer_init(&BufferInitDescriptor { label: None, contents, usage })
        })
    }
}

/// What was drawn since [`Drawing::clear`], with positions in the world.
#[derive(Default)]
pub(crate) struct Frame {
    pub(crate) lines: Vec<([RVec3; 2], Color)>,
    pub(crate) triangles: Vec<([RVec3; 3], Color)>,
    pub(crate) geometries: Vec<(GeometryInstance, GeometryRef)>,
    /// With the color and the height of a line of the text.
    pub(crate) texts: Vec<(RVec3, String, Color, f32)>,
}

impl Frame {
    /// If a [`Picture`](crate::Picture) can draw it, for a frame that comes from a file. A larger buffer than `MAX` is a
    /// panic of `wgpu`, and far too many triangles would block the graphics device.
    pub(crate) fn is_drawable(&self) -> bool {
        const MAX: usize = 256 << 20;
        let characters: usize = self.texts.iter().map(|text| text.1.len()).sum();
        // With the bytes of a line, a triangle, a geometry that is drawn from both sides, and at most of a character
        let counts =
            [(self.lines.len(), 32), (self.triangles.len(), 108), (self.geometries.len(), 264), (characters, 3840)];
        let mut total = 0;
        counts.iter().all(|(count, size)| *count <= MAX / size)
            && self.geometries.iter().all(|(instance, geometry)| {
                let meshes = geometry.lods.iter().filter_map(|lod| lod.batch.downcast_ref::<Mesh>());
                let is_affine = (0..3).all(|i| instance.model_matrix.get_column4(i).get_w() == 0.0);
                // First the number of levels: many of them would take long for each geometry
                is_affine && geometry.lods.len() <= 64 && {
                    let size = meshes.map(|mesh| mesh.vertices.len()).max().unwrap_or(0);
                    total += size as u64;
                    size <= MAX && total <= 1 << 35
                }
            })
    }
}

/// Collects what a sample draws, for one [`Picture`](crate::Picture).
#[derive(Default)]
pub struct Drawing {
    base: DebugRendererBase,
    frame: Mutex<Frame>,
}

impl Drawing {
    /// Forgets the last frame.
    pub fn clear(&self) {
        *self.frame() = Frame::default();
        (self as &dyn DebugRenderer).next_frame();
    }

    pub(crate) fn frame(&self) -> MutexGuard<'_, Frame> {
        lock(&self.frame)
    }
}

/// The shader reads from alpha if something has a shadow.
pub(crate) fn with_shadow(color: Color, cast_shadow: CastShadow) -> Color {
    Color { a: if cast_shadow == CastShadow::On { 255 } else { 0 }, ..color }
}

impl DebugRenderer for Drawing {
    fn base(&self) -> &DebugRendererBase {
        &self.base
    }

    fn draw_line(&self, from: RVec3, to: RVec3, color: Color) {
        self.frame().lines.push(([from, to], color));
    }

    fn draw_triangle(&self, vertices: [RVec3; 3], color: Color, cast_shadow: CastShadow) {
        self.frame().triangles.push((vertices, with_shadow(color, cast_shadow)));
    }

    fn create_triangle_batch(&self, triangles: &[Triangle]) -> Batch {
        Batch::new(Mesh::new(triangles.iter().flat_map(|triangle| &triangle.v)))
    }

    fn create_indexed_batch(&self, vertices: &[Vertex], indices: &[u32]) -> Batch {
        Batch::new(Mesh::new(indices.iter().map(|i| &vertices[*i as usize])))
    }

    fn draw_geometry_with_bounds(&self, instance: &GeometryInstance, geometry: &GeometryRef) {
        self.frame().geometries.push((*instance, geometry.clone()));
    }

    fn draw_text_3d(&self, position: RVec3, text: &str, color: Color, height: f32) {
        self.frame().texts.push((position, text.into(), color, height));
    }
}
