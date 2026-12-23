// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `GetTrianglesStart` and `GetTrianglesNext`. C++ calls the context `HSGetTrianglesContext`.

use super::HeightFieldShape;
use super::query::is_valid;
use super::walk::{HeightFieldVisitor, Walk};
use crate::PhysicsMaterialRef;
use crate::scale_helpers::is_inside_out;
use crate::shape::get_triangles_context::{GetTrianglesContext, Triangles};
use rustyjolt_geometry::{AABox, AABox4, ChildrenToVisit, OrientedBox, aabox4_scale, aabox4_vs_oriented_box};
use rustyjolt_math::{Float3, Mat44, Quat, UVec4, Vec3};

/// The triangles in a box that were not returned yet.
pub(crate) struct HeightFieldTriangles<'a> {
    shape: &'a HeightFieldShape,
    walk: Walk,
    local_box: OrientedBox,
    scale: Vec3,
    local_to_world: Mat44,
    is_inside_out: bool,
    /// The index of the first triangle of the block that the walk stopped in which was not returned yet.
    first_triangle: usize,
}

/// Writes triangles until the buffer is full.
struct GetTrianglesVisitor<'a> {
    shape: &'a HeightFieldShape,
    local_box: &'a OrientedBox,
    scale: Vec3,
    local_to_world: Mat44,
    is_inside_out: bool,
    first_triangle: usize,
    /// The index of the next triangle of the block.
    current_triangle: usize,
    max_triangles: usize,
    num_triangles: usize,
    vertices: &'a mut [Float3],
    materials: Option<&'a mut [PhysicsMaterialRef]>,
    is_full: bool,
}

impl HeightFieldVisitor for GetTrianglesVisitor<'_> {
    #[inline(always)]
    fn should_abort(&self) -> bool {
        self.is_full
    }

    #[inline(always)]
    fn visit_ranges(&mut self, bounds: &AABox4, _stack_top: usize) -> ChildrenToVisit {
        // Start counting triangles again
        self.current_triangle = 0;
        let scaled = aabox4_scale(self.scale, bounds);
        let hits = aabox4_vs_oriented_box(self.local_box, &scaled, 1.0e-6);
        ChildrenToVisit::from_hits(UVec4::and(hits, is_valid(bounds)))
    }

    #[inline(always)]
    fn visit_triangle(&mut self, x: u32, y: u32, _triangle: u32, v0: Vec3, v1: Vec3, v2: Vec3) {
        // A walk that goes on starts with the block that it stopped in: skip what was returned
        let current_triangle = self.current_triangle;
        self.current_triangle += 1;
        if current_triangle < self.first_triangle {
            return;
        }
        self.first_triangle = 0;

        if self.num_triangles == self.max_triangles {
            self.first_triangle = current_triangle;
            self.is_full = true;
            return;
        }

        let i = self.num_triangles;
        let triangle = if self.is_inside_out { [v0, v2, v1] } else { [v0, v1, v2] };
        self.vertices[3 * i..][..3].copy_from_slice(&triangle.map(|v| (self.local_to_world * v).store_float3()));
        if let Some(materials) = &mut self.materials {
            materials[i] = self.shape.get_material_at(x, y);
        }
        self.num_triangles += 1;
    }
}

impl<'a> HeightFieldTriangles<'a> {
    pub(super) fn start(
        shape: &'a HeightFieldShape,
        bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'a> {
        let world_to_local = Mat44::inverse_rotation_translation(rotation, position_com);
        GetTrianglesContext(Triangles::HeightField(Box::new(Self {
            shape,
            walk: Walk::default(),
            local_box: OrientedBox::from_box(world_to_local, bounds),
            scale,
            local_to_world: Mat44::rotation_translation(rotation, position_com) * Mat44::scale(scale),
            is_inside_out: is_inside_out(scale),
            first_triangle: 0,
        })))
    }

    /// See [`GetTrianglesContext::get_triangles_next`].
    pub(crate) fn get_triangles_next(
        &mut self,
        max_triangles: usize,
        vertices: &mut [Float3],
        materials: Option<&mut [PhysicsMaterialRef]>,
    ) -> usize {
        if self.walk.is_done() {
            return 0;
        }
        let mut visitor = GetTrianglesVisitor {
            shape: self.shape,
            local_box: &self.local_box,
            scale: self.scale,
            local_to_world: self.local_to_world,
            is_inside_out: self.is_inside_out,
            first_triangle: self.first_triangle,
            current_triangle: 0,
            max_triangles,
            num_triangles: 0,
            vertices,
            materials,
            is_full: false,
        };
        self.walk.run(self.shape, &mut visitor);
        self.first_triangle = visitor.first_triangle;
        visitor.num_triangles
    }
}
