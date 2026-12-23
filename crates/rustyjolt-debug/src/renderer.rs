// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Batch, DebugRendererBase, GeometryRef};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Color, Float2, Float3, RMat44, RVec3, Vec3};

/// Whether a shape casts a shadow. C++: `ECastShadow`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CastShadow {
    /// Casts a shadow.
    On = 0,
    /// Casts no shadow.
    Off = 1,
}

/// How triangles are drawn. C++: `EDrawMode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DrawMode {
    /// Filled.
    Solid = 0,
    /// Only the edges.
    Wireframe = 1,
}

/// Which side of a triangle is not drawn. C++: `ECullMode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CullMode {
    /// Does not draw back faces.
    CullBackFace = 0,
    /// Does not draw front faces.
    CullFrontFace = 1,
    /// Draws both sides.
    Off = 2,
}

/// A vertex of a batch.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[allow(missing_docs)]
pub struct Vertex {
    pub position: Float3,
    pub normal: Float3,
    pub uv: Float2,
    pub color: Color,
}

/// A triangle of a batch.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Triangle {
    /// The corners, counter clockwise.
    pub v: [Vertex; 3],
}

impl Triangle {
    fn with_normal(positions: [Vec3; 3], color: Color, normal: Vec3) -> Self {
        let normal = normal.store_float3();
        Self { v: positions.map(|p| Vertex { position: p.store_float3(), normal, uv: Float2::default(), color }) }
    }

    /// The bounds of the corners. C++: `DebugRenderer::sCalculateBounds`.
    pub fn calculate_bounds(triangles: &[Self]) -> AABox {
        calculate_bounds(triangles.iter().flat_map(|triangle| &triangle.v))
    }

    /// A triangle with a face normal, which is zero for a triangle without area, and zero texture coordinates.
    pub fn new(v1: Vec3, v2: Vec3, v3: Vec3, color: Color) -> Self {
        let mut normal = (v2 - v1).cross(v3 - v1);
        let length = normal.length();
        if length > 0.0 {
            normal /= length;
        }
        Self::with_normal([v1, v2, v3], color, normal)
    }

    /// A triangle with texture coordinates in the plane of the triangle. A triangle without area gets NaN.
    pub fn with_uv(v1: Vec3, v2: Vec3, v3: Vec3, color: Color, uv_origin: Vec3, uv_direction: Vec3) -> Self {
        let normal = (v2 - v1).cross(v3 - v1).normalized();
        let mut triangle = Self::with_normal([v1, v2, v3], color, normal);
        let axis2 = normal.cross(uv_direction);
        for (vertex, position) in triangle.v.iter_mut().zip([v1, v2, v3]) {
            let uv = position - uv_origin;
            vertex.uv = Float2::new(uv_direction.dot(uv), axis2.dot(uv));
        }
        triangle
    }
}

pub(crate) fn calculate_bounds<'a>(vertices: impl IntoIterator<Item = &'a Vertex>) -> AABox {
    let mut bounds = AABox::default();
    vertices.into_iter().for_each(|v| bounds.encapsulate(Vec3::from(v.position)));
    bounds
}

/// The arguments of [`DebugRenderer::draw_geometry_with_bounds`] besides the geometry.
#[derive(Clone, Copy, Debug)]
pub struct GeometryInstance {
    /// From the space of the geometry to world space.
    pub model_matrix: RMat44,
    /// Bounds of the geometry in world space.
    pub world_space_bounds: AABox,
    /// The squared scale of the model matrix, for [`Geometry::get_lod`](crate::Geometry::get_lod).
    pub lod_scale_sq: f32,
    /// Is multiplied with the colors of the vertices.
    pub model_color: Color,
    /// Which faces are not drawn.
    pub cull_mode: CullMode,
    /// Whether it casts a shadow.
    pub cast_shadow: CastShadow,
    /// Filled or wireframe.
    pub draw_mode: DrawMode,
}

/// What a renderer implements. All other drawing functions are methods of `dyn DebugRenderer`; a concrete renderer
/// reaches them with `(&renderer as &dyn DebugRenderer)`.
///
/// The functions that make batches must not draw: the predefined shapes are made with them at their first use.
pub trait DebugRenderer: Send + Sync {
    /// The predefined shapes and the caches. Make one with `DebugRendererBase::default()` and return it here.
    fn base(&self) -> &DebugRendererBase;

    /// Draws a line.
    fn draw_line(&self, from: RVec3, to: RVec3, color: Color);

    /// Draws one triangle, without its back face.
    fn draw_triangle(&self, vertices: [RVec3; 3], color: Color, cast_shadow: CastShadow);

    /// Makes a batch of triangles. C++: `CreateTriangleBatch`.
    fn create_triangle_batch(&self, triangles: &[Triangle]) -> Batch;

    /// Makes a batch of indexed triangles. C++: `CreateTriangleBatch`.
    fn create_indexed_batch(&self, vertices: &[Vertex], indices: &[u32]) -> Batch;

    /// Draws a geometry. C++: `DrawGeometry` with the bounds.
    fn draw_geometry_with_bounds(&self, instance: &GeometryInstance, geometry: &GeometryRef);

    /// Draws text.
    fn draw_text_3d(&self, position: RVec3, text: &str, color: Color, height: f32);
}
