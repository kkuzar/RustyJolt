// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `DebugRendererSimple`: a renderer for who can only draw lines and triangles.

use crate::{
    Batch, CastShadow, DebugRenderer, DebugRendererBase, DrawMode, GeometryInstance, GeometryRef, Triangle, Vertex,
};
use rustyjolt_core::sync::Mutex;
use rustyjolt_math::{Color, RVec3, Vec3};
use std::sync::PoisonError;

/// What a user of [`DebugRendererSimple`] implements. C++ derives a class from it.
pub trait SimpleOutput: Send + Sync {
    /// Draws a line.
    fn draw_line(&self, from: RVec3, to: RVec3, color: Color);

    /// Draws one triangle. Without an own version its three edges are drawn.
    fn draw_triangle(&self, [v1, v2, v3]: [RVec3; 3], color: Color, _cast_shadow: CastShadow) {
        self.draw_line(v1, v2, color);
        self.draw_line(v2, v3, color);
        self.draw_line(v3, v1, color);
    }

    /// Draws text.
    fn draw_text_3d(&self, position: RVec3, text: &str, color: Color, height: f32);
}

/// The data of a batch: its triangles.
struct Triangles(Vec<Triangle>);

/// Turns every geometry into calls of a [`SimpleOutput`]. Not the fastest way to draw.
pub struct DebugRendererSimple<T> {
    /// Gets the lines, triangles and texts.
    pub output: T,
    base: DebugRendererBase,
    camera_position: Mutex<Option<RVec3>>,
}

impl<T: SimpleOutput> DebugRendererSimple<T> {
    /// Makes the predefined shapes at once, as C++.
    pub fn new(output: T) -> Self {
        let renderer = Self { output, base: DebugRendererBase::default(), camera_position: Mutex::new(None) };
        (&renderer as &dyn DebugRenderer).initialize();
        renderer
    }

    /// Call it every frame: it selects the level of detail. Without it the most detailed one is drawn.
    pub fn set_camera_pos(&self, camera_position: RVec3) {
        *self.camera_position.lock().unwrap_or_else(PoisonError::into_inner) = Some(camera_position);
    }
}

impl<T: SimpleOutput> DebugRenderer for DebugRendererSimple<T> {
    fn base(&self) -> &DebugRendererBase {
        &self.base
    }

    fn draw_line(&self, from: RVec3, to: RVec3, color: Color) {
        self.output.draw_line(from, to, color);
    }

    fn draw_triangle(&self, vertices: [RVec3; 3], color: Color, cast_shadow: CastShadow) {
        self.output.draw_triangle(vertices, color, cast_shadow);
    }

    fn create_triangle_batch(&self, triangles: &[Triangle]) -> Batch {
        Batch::new(Triangles(triangles.to_vec()))
    }

    /// Panics when an index is not a vertex.
    fn create_indexed_batch(&self, vertices: &[Vertex], indices: &[u32]) -> Batch {
        let corners = |t: &[u32; 3]| Triangle { v: [0, 1, 2].map(|i| vertices[t[i] as usize]) };
        let triangles =
            if vertices.is_empty() { Vec::new() } else { indices.as_chunks::<3>().0.iter().map(corners).collect() };
        Batch::new(Triangles(triangles))
    }

    /// A geometry without levels, or with a batch of another renderer, draws nothing.
    fn draw_geometry_with_bounds(&self, instance: &GeometryInstance, geometry: &GeometryRef) {
        let camera = *self.camera_position.lock().unwrap_or_else(PoisonError::into_inner);
        let lod = match camera {
            #[cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))]
            Some(camera) => geometry.get_lod(Vec3::from(camera), &instance.world_space_bounds, instance.lod_scale_sq),
            None => geometry.lods.first(),
        };
        let Some(Triangles(triangles)) = lod.and_then(|lod| lod.batch.downcast_ref()) else {
            return;
        };
        for triangle in triangles {
            let vertices = triangle.v.map(|v| instance.model_matrix * Vec3::from(v.position));
            let color = instance.model_color * triangle.v[0].color;
            match instance.draw_mode {
                DrawMode::Wireframe => {
                    let [v1, v2, v3] = vertices;
                    self.draw_line(v1, v2, color);
                    self.draw_line(v2, v3, color);
                    self.draw_line(v3, v1, color);
                }
                DrawMode::Solid => self.draw_triangle(vertices, color, instance.cast_shadow),
            }
        }
    }

    fn draw_text_3d(&self, position: RVec3, text: &str, color: Color, height: f32) {
        self.output.draw_text_3d(position, text, color, height);
    }
}
