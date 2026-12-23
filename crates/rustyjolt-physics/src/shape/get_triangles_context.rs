// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::convex_hull_shape::HullTriangles;
use super::height_field_shape::HeightFieldTriangles;
use super::mesh_shape::MeshTriangles;
use super::tapered_cylinder_shape::TaperedCylinderTriangles;
use crate::soft_body::SoftBodyTriangles;
use crate::{CustomShape, ESupportMode, PhysicsMaterialRef, Shape, SupportBuffer};
use rustyjolt_geometry::Support;
use rustyjolt_math::{Float3, JPH_PI, Mat44, Vec3, cos, sin};
use std::sync::OnceLock;

/// The triangles of a shape, from [`Shape::get_triangles_start`]. The default has none.
#[derive(Default)]
pub struct GetTrianglesContext<'a>(pub(super) Triangles<'a>);

/// The triangles that were not returned yet. The larger variants are on the heap, so that the others stay small.
#[derive(Default)]
#[allow(dead_code, reason = "the shapes are not ported yet")]
pub(super) enum Triangles<'a> {
    #[default]
    Empty,
    VertexLists(VertexLists<'a>),
    Fixed(Fixed),
    TaperedCylinder(TaperedCylinderTriangles<'a>),
    Hull(HullTriangles<'a>),
    Mesh(Box<MeshTriangles<'a>>),
    HeightField(Box<HeightFieldTriangles<'a>>),
    SoftBody(SoftBodyTriangles),
}

/// `GetTrianglesContextVertexList`, `GetTrianglesContextMultiVertexList` and `CSGetTrianglesContext` in C++.
pub(super) struct VertexLists<'a> {
    is_inside_out: bool,
    /// The matrix to world space and the vertices of each part.
    parts: [(Mat44, &'a [Vec3]); 3],
    /// The support points of this shape in the directions `parts` are the vertices. `None` for the vertices themselves.
    shape: Option<&'a dyn CustomShape>,
    material: PhysicsMaterialRef,
}

/// One or two triangles in world space.
pub(super) struct Fixed {
    vertices: [Float3; 6],
    num_triangles: usize,
    material: PhysicsMaterialRef,
}

impl<'a> GetTrianglesContext<'a> {
    pub(super) fn new(
        local_to_world: Mat44,
        is_inside_out: bool,
        vertices: &'a [Vec3],
        shape: Option<&'a dyn CustomShape>,
        material: PhysicsMaterialRef,
    ) -> Self {
        let mut parts = [(Mat44::identity(), &[][..]); 3];
        parts[0] = (local_to_world, vertices);
        Self(Triangles::VertexLists(VertexLists { is_inside_out, parts, shape, material }))
    }

    /// At most 3 parts, each with its matrix to world space. C++ calls it `GetTrianglesContextMultiVertexList`.
    pub(super) fn from_parts(is_inside_out: bool, list: &[(Mat44, &'a [Vec3])], material: PhysicsMaterialRef) -> Self {
        let mut parts = [(Mat44::identity(), &[][..]); 3];
        parts[..list.len()].copy_from_slice(list);
        Self(Triangles::VertexLists(VertexLists { is_inside_out, parts, shape: None, material }))
    }

    pub(crate) fn soft_body(triangles: SoftBodyTriangles) -> Self {
        Self(Triangles::SoftBody(triangles))
    }

    /// One or two triangles in world space, for the triangle and the plane.
    #[allow(dead_code, reason = "for the triangle and the plane")]
    pub(super) fn fixed(triangles: &[[Vec3; 3]], material: PhysicsMaterialRef) -> Self {
        let mut vertices = [Float3::default(); 6];
        for (to, v) in vertices.iter_mut().zip(triangles.as_flattened()) {
            *to = v.store_float3();
        }
        Self(Triangles::Fixed(Fixed { vertices, num_triangles: triangles.len(), material }))
    }

    /// Writes the next triangles, 3 vertices each, and returns their number. After the last triangle this is 0; it can be
    /// less than `max_triangles` before that.
    ///
    /// `max_triangles` is at least [`Shape::GET_TRIANGLES_MIN_TRIANGLES_REQUESTED`], and the slices have places for all of
    /// them. Triangles can be outside of the box.
    pub fn get_triangles_next(
        &mut self,
        max_triangles: usize,
        vertices: &mut [Float3],
        materials: Option<&mut [PhysicsMaterialRef]>,
    ) -> usize {
        debug_assert!(max_triangles >= Shape::GET_TRIANGLES_MIN_TRIANGLES_REQUESTED);
        let (num_triangles, material) = match &mut self.0 {
            Triangles::Empty => return 0,
            Triangles::VertexLists(t) => (t.get_vertices_next(max_triangles * 3, vertices) / 3, &t.material),
            Triangles::Fixed(t) => {
                let num_triangles = std::mem::take(&mut t.num_triangles);
                vertices[..num_triangles * 3].copy_from_slice(&t.vertices[..num_triangles * 3]);
                (num_triangles, &t.material)
            }
            Triangles::TaperedCylinder(t) => return t.get_triangles_next(max_triangles, vertices, materials),
            Triangles::Hull(t) => return t.get_triangles_next(max_triangles, vertices, materials),
            Triangles::Mesh(t) => return t.get_triangles_next(max_triangles, vertices, materials),
            Triangles::HeightField(t) => return t.get_triangles_next(max_triangles, vertices, materials),
            Triangles::SoftBody(t) => return t.get_triangles_next(max_triangles, vertices, materials),
        };
        if let Some(materials) = materials {
            materials[..num_triangles].fill(material.clone());
        }
        num_triangles
    }
}

impl VertexLists<'_> {
    /// Writes at most `max_vertices` vertices and returns their number.
    fn get_vertices_next(&mut self, max_vertices: usize, out: &mut [Float3]) -> usize {
        let mut buffer = SupportBuffer::default();
        let support = self
            .shape
            .and_then(|s| s.get_support_function(ESupportMode::IncludeConvexRadius, &mut buffer, Vec3::one()));
        let order = if self.is_inside_out { [0, 2, 1] } else { [0, 1, 2] };
        let mut length = 0;
        for (local_to_world, vertices) in &mut self.parts {
            let (next, rest) = vertices.split_at(vertices.len().min(max_vertices - length));
            *vertices = rest;
            for (out, triangle) in out[length..][..next.len()].chunks_exact_mut(3).zip(next.chunks_exact(3)) {
                for (out, i) in out.iter_mut().zip(order) {
                    let v = support.map_or(triangle[i], |s| s.get_support(triangle[i]));
                    *out = (*local_to_world * v).store_float3();
                }
            }
            length += next.len();
        }
        length
    }
}

/// The triangles of a sphere with radius 1, first the half with positive Y. C++ calls it
/// `ConvexShape::sUnitSphereTriangles`.
pub(super) fn unit_sphere_triangles() -> &'static [Vec3] {
    /// Divides the triangle `level` times.
    fn add(vertices: &mut Vec<Vec3>, v1: Vec3, v2: Vec3, v3: Vec3, level: u32) {
        if level == 0 {
            vertices.extend([v1, v2, v3]);
            return;
        }
        let [center1, center2, center3] = [v1 + v2, v2 + v3, v3 + v1].map(Vec3::normalized);
        add(vertices, v1, center1, center3, level - 1);
        add(vertices, center1, center2, center3, level - 1);
        add(vertices, center1, v2, center2, level - 1);
        add(vertices, center3, center2, v3, level - 1);
    }

    static TRIANGLES: OnceLock<Vec<Vec3>> = OnceLock::new();
    TRIANGLES.get_or_init(|| {
        let (x, y, z) = (Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z());
        let mut vertices = Vec::new();
        for [v1, v2, v3] in
            [[x, y, z], [y, -x, z], [y, x, -z], [-x, y, -z], [-x, -y, z], [-y, x, z], [x, -y, -z], [-y, -x, -z]]
        {
            add(&mut vertices, v1, v2, v3, 2);
        }
        vertices
    })
}

/// The triangles of the side of a cylinder with radius 1 from -1 to 1. C++ calls it `sCapsuleMiddleTriangles`.
pub(super) fn unit_open_cylinder_triangles() -> &'static [Vec3] {
    static TRIANGLES: OnceLock<Vec<Vec3>> = OnceLock::new();
    TRIANGLES.get_or_init(|| {
        const NUM_VERTICES: u8 = 16;
        let point = |i: u8, y| {
            let angle = 2.0 * JPH_PI * (f32::from(i) / f32::from(NUM_VERTICES));
            Vec3::new(sin(angle), y, cos(angle))
        };
        let quad = |i| {
            let (t1, t2, b1, b2) = (point(i, 1.0), point(i + 1, 1.0), point(i, -1.0), point(i + 1, -1.0));
            [t1, b1, t2, t2, b1, b2]
        };
        (0..NUM_VERTICES).flat_map(quad).collect()
    })
}
