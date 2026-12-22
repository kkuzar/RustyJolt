// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::scale_helpers::{is_inside_out, is_uniform_scale};
use crate::*;
use rustyjolt_geometry::closest_point::get_closest_point_on_triangle;
use rustyjolt_math::{Mat44, Vec3, square};

/// The edges that must be active for each set of [`get_closest_point_on_triangle`]: a vertex is on two edges.
const CLOSEST_FEATURE_TO_ACTIVE_EDGES_MASK: [u8; 8] = [
    0b000, // Invalid
    0b101, // Vertex 1 -> edge 1 or 3
    0b011, // Vertex 2 -> edge 1 or 2
    0b001, // Vertex 1 & 2 -> edge 1
    0b110, // Vertex 3 -> edge 2 or 3
    0b100, // Vertex 1 & 3 -> edge 3
    0b010, // Vertex 2 & 3 -> edge 2
    0b111, // The interior, where the normal is already right. C++ tests it separately
];

/// Collides a sphere with one or more triangles.
///
/// The public fields are protected in C++: the code that walks through a mesh or a height field needs them to skip triangles.
pub struct CollideSphereVsTriangles<'a, 'c> {
    /// Receives the hits.
    pub collector: &'a mut CollideShapeCollector<'c>,
    /// The scale of the triangles.
    pub scale2: Vec3,
    /// The center of the sphere in the space of the triangles.
    pub sphere_center_in2: Vec3,
    /// The square of the radius plus the maximum separation distance.
    pub radius_plus_max_separation_sq: f32,
    settings: &'a CollideShapeSettings,
    transform2: Mat44,
    sub_shape_id1: SubShapeID,
    /// -1 if the triangles are inside out, 1 if not.
    scale_sign2: f32,
    radius: f32,
}

impl<'a, 'c> CollideSphereVsTriangles<'a, 'c> {
    /// See [`CollideConvexVsTriangles::new`].
    pub fn new(
        shape1: &SphereShape,
        scale1: Vec3,
        scale2: Vec3,
        center_of_mass_transform1: Mat44,
        center_of_mass_transform2: Mat44,
        sub_shape_id1: SubShapeID,
        settings: &'a CollideShapeSettings,
        collector: &'a mut CollideShapeCollector<'c>,
    ) -> Self {
        debug_assert!(is_uniform_scale(scale1.abs()));
        let radius = scale1.get_x().abs() * shape1.get_radius();
        Self {
            collector,
            scale2,
            sphere_center_in2: center_of_mass_transform2.multiply_3x3_transposed(
                center_of_mass_transform1.get_translation() - center_of_mass_transform2.get_translation(),
            ),
            radius_plus_max_separation_sq: square(radius + settings.max_separation_distance),
            settings,
            transform2: center_of_mass_transform2,
            sub_shape_id1,
            scale_sign2: if is_inside_out(scale2) { -1.0 } else { 1.0 },
            radius,
        }
    }

    /// See [`CollideConvexVsTriangles::collide`].
    #[inline]
    pub fn collide(&mut self, v0: Vec3, v1: Vec3, v2: Vec3, active_edges: u8, sub_shape_id2: SubShapeID) {
        // Scale triangle and make it relative to the center of the sphere
        let v0 = self.scale2 * v0 - self.sphere_center_in2;
        let v1 = self.scale2 * v1 - self.sphere_center_in2;
        let v2 = self.scale2 * v2 - self.sphere_center_in2;

        // Calculate triangle normal
        let triangle_normal = self.scale_sign2 * (v1 - v0).cross(v2 - v0);

        // Backface check
        let back_facing = triangle_normal.dot(v0) > 0.0;
        if self.settings.back_face_mode == EBackFaceMode::IgnoreBackFaces && back_facing {
            return;
        }

        // Check if we collide with the sphere
        let (mut point2, closest_feature) = get_closest_point_on_triangle::<false>(v0, v1, v2);
        let point2_len_sq = point2.length_sq();
        if point2_len_sq > self.radius_plus_max_separation_sq {
            return;
        }

        // Calculate penetration depth
        let penetration_depth = self.radius - point2_len_sq.sqrt();
        if -penetration_depth >= self.collector.get_early_out_fraction() {
            return;
        }

        // Calculate penetration axis, direction along which to push 2 to move it out of collision (this is always away from
        // the sphere center)
        let mut penetration_axis = point2.normalized_or(Vec3::axis_y());

        // Calculate the point on the sphere
        let mut point1 = self.radius * penetration_axis;

        // Check if we have enabled active edge detection
        debug_assert!(closest_feature != 0);
        if self.settings.base.active_edge_mode == EActiveEdgeMode::CollideOnlyWithActive
            // For an interior hit we should already have the right normal
            && closest_feature != 0b111
            // If we didn't hit an active edge we should take the triangle normal
            && active_edges & CLOSEST_FEATURE_TO_ACTIVE_EDGES_MASK[(closest_feature & 7) as usize] == 0
            // Shouldn't take triangle normal if it's degenerate
            && !triangle_normal.is_near_zero(1.0e-12)
        {
            // Convert the active edge velocity hint to local space
            let movement_direction =
                self.transform2.multiply_3x3_transposed(self.settings.base.active_edge_movement_direction);

            // See `active_edges::fix_normal`. If penetration_axis affects the movement less than the triangle normal we keep
            // penetration_axis.
            let new_penetration_axis = if back_facing { triangle_normal } else { -triangle_normal };
            if movement_direction.dot(penetration_axis) * new_penetration_axis.length()
                >= movement_direction.dot(new_penetration_axis)
            {
                penetration_axis = new_penetration_axis;
            }
        }

        // Convert to world space
        point1 = self.transform2 * (self.sphere_center_in2 + point1);
        point2 = self.transform2 * (self.sphere_center_in2 + point2);
        let mut result = CollideShapeResult::new(
            point1,
            point2,
            self.transform2.multiply_3x3(penetration_axis),
            penetration_depth,
            self.sub_shape_id1,
            sub_shape_id2,
            TransformedShape::get_body_id(self.collector.get_context()),
        );

        // Gather faces. The sphere doesn't have a supporting face
        if self.settings.base.collect_faces_mode == ECollectFacesMode::CollectFaces {
            // When inside out, we need to swap the triangle winding
            let face = if self.scale_sign2 < 0.0 { [v0, v2, v1] } else { [v0, v1, v2] };
            result.shape2_face = face.into_iter().map(|v| self.transform2 * (self.sphere_center_in2 + v)).collect();
        }

        self.collector.add_hit(&result);
    }
}
