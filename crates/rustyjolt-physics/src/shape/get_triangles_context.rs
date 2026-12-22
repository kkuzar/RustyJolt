// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{CustomShape, ESupportMode, PhysicsMaterialRef, Shape, SupportBuffer};
use rustyjolt_geometry::Support;
use rustyjolt_math::{Float3, Mat44, Vec3};
use std::sync::OnceLock;

/// The triangles of a shape, from [`Shape::get_triangles_start`]. The default has none.
#[derive(Default)]
pub struct GetTrianglesContext<'a>(Option<Triangles<'a>>);

/// `GetTrianglesContextVertexList` and `CSGetTrianglesContext` in C++.
struct Triangles<'a> {
    local_to_world: Mat44,
    is_inside_out: bool,
    /// The vertices that were not returned yet.
    vertices: &'a [Vec3],
    /// The support points of this shape in the directions `vertices` are the vertices. `None` for the vertices themselves.
    shape: Option<&'a dyn CustomShape>,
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
        Self(Some(Triangles { local_to_world, is_inside_out, vertices, shape, material }))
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
        let Some(t) = &mut self.0 else { return 0 };
        let (next, rest) = t.vertices.split_at(t.vertices.len().min(max_triangles * 3));
        t.vertices = rest;

        let mut buffer = SupportBuffer::default();
        let support =
            t.shape.and_then(|s| s.get_support_function(ESupportMode::IncludeConvexRadius, &mut buffer, Vec3::one()));
        let order = if t.is_inside_out { [0, 2, 1] } else { [0, 1, 2] };
        for (out, triangle) in vertices[..next.len()].chunks_exact_mut(3).zip(next.chunks_exact(3)) {
            for (out, i) in out.iter_mut().zip(order) {
                let v = support.map_or(triangle[i], |s| s.get_support(triangle[i]));
                *out = (t.local_to_world * v).store_float3();
            }
        }

        let num_triangles = next.len() / 3;
        if let Some(materials) = materials {
            materials[..num_triangles].fill(t.material.clone());
        }
        num_triangles
    }
}

/// The triangles of a sphere with radius 1. C++ calls it `ConvexShape::sUnitSphereTriangles`.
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
