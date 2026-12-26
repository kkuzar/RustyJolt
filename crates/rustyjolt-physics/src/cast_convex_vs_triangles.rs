// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::scale_helpers::is_inside_out;
use crate::*;
use rustyjolt_geometry::{CastShapeHit, EPAPenetrationDepth, TriangleConvexSupport};
use rustyjolt_math::{Mat44, Vec3};

/// Casts a convex shape against one or more triangles.
///
/// The public fields are protected in C++: the code that walks through a mesh or a height field needs them to skip triangles.
pub struct CastConvexVsTriangles<'a, 'c> {
    /// Receives the hits.
    pub collector: &'a mut CastShapeCollector<'c>,
    /// The scale of the triangles.
    pub scale: Vec3,
    shape_cast: &'a ShapeCast<'a>,
    settings: &'a ShapeCastSettings,
    center_of_mass_transform2: Mat44,
    sub_shape_id1: SubShapeID,
    /// The memory for the support function, until it exists.
    buffer: Option<&'a mut SupportBuffer>,
    support: Option<ConvexSupport<'a>>,
    /// -1 if the triangles are inside out, 1 if not.
    scale_sign: f32,
}

impl<'a, 'c> CastConvexVsTriangles<'a, 'c> {
    /// The cast is relative to the triangles, whose scale is `scale`. `center_of_mass_transform2`, without scale, brings the
    /// results to world space. `buffer` is memory for the support function, see [`SupportBuffer`].
    pub fn new(
        shape_cast: &'a ShapeCast<'a>,
        settings: &'a ShapeCastSettings,
        scale: Vec3,
        center_of_mass_transform2: Mat44,
        id1: SubShapeIDCreator,
        collector: &'a mut CastShapeCollector<'c>,
        buffer: &'a mut SupportBuffer,
    ) -> Self {
        debug_assert!(shape_cast.shape.get_type() == EShapeType::Convex);
        Self {
            collector,
            scale,
            shape_cast,
            settings,
            center_of_mass_transform2,
            sub_shape_id1: id1.get_id(),
            buffer: Some(buffer),
            support: None,
            scale_sign: if is_inside_out(scale) { -1.0 } else { 1.0 },
        }
    }

    /// Casts the shape against a triangle. See [`CollideConvexVsTriangles::collide`] for the parameters.
    #[inline]
    pub fn cast(&mut self, v0: Vec3, v1: Vec3, v2: Vec3, active_edges: u8, sub_shape_id2: SubShapeID) {
        // Scale triangle
        let v0 = self.scale * v0;
        let v1 = self.scale * v1;
        let v2 = self.scale * v2;

        // Calculate triangle normal
        let triangle_normal = self.scale_sign * (v1 - v0).cross(v2 - v0);

        // Backface check
        let back_facing = triangle_normal.dot(self.shape_cast.direction) > 0.0;
        if self.settings.back_face_mode_triangles == EBackFaceMode::IgnoreBackFaces && back_facing {
            return;
        }

        self.cast_front_facing(&[v0, v1, v2], &triangle_normal, back_facing, active_edges, sub_shape_id2);
    }

    /// The rest of [`Self::cast`] after the test for the back of the triangle.
    #[inline(never)]
    fn cast_front_facing(
        &mut self,
        &[v0, v1, v2]: &[Vec3; 3],
        &triangle_normal: &Vec3,
        back_facing: bool,
        active_edges: u8,
        sub_shape_id2: SubShapeID,
    ) {
        // Create the support function of the cast shape
        if let Some(buffer) = self.buffer.take() {
            // Determine if we want to use the actual shape or a shrunken shape with convex radius
            let mode = if self.settings.use_shrunken_shape_and_convex_radius {
                ESupportMode::ExcludeConvexRadius
            } else {
                ESupportMode::Default
            };
            self.support = self.shape_cast.shape.get_support_function(mode, buffer, self.shape_cast.scale);
        }
        let Some(support) = &self.support else { return };

        let mut pen_depth = EPAPenetrationDepth::default();
        pen_depth.set_continue_cast(self.settings.continue_cast);
        let hit = pen_depth.cast_shape(
            self.shape_cast.center_of_mass_start,
            self.shape_cast.direction,
            self.settings.base.collision_tolerance,
            self.settings.base.penetration_tolerance,
            support,
            &TriangleConvexSupport([v0, v1, v2]),
            support.get_convex_radius() + self.settings.extra_convex_radius,
            0.0,
            self.settings.return_deepest_point,
            self.collector.get_early_out_fraction(),
        );
        let Some(CastShapeHit { lambda: fraction, point_a, point_b, axis: mut contact_normal }) = hit else { return };

        // Check if we have enabled active edge detection
        if self.settings.base.active_edge_mode == EActiveEdgeMode::CollideOnlyWithActive
            && active_edges != 0b111
            // Shouldn't take triangle normal if it's degenerate
            && !triangle_normal.is_near_zero(1.0e-12)
        {
            // Convert the active edge velocity hint to local space
            let movement_direction = self
                .center_of_mass_transform2
                .multiply_3x3_transposed(self.settings.base.active_edge_movement_direction);

            // Update the contact normal to account for active edges
            // Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
            let normal = if back_facing { triangle_normal } else { -triangle_normal };
            contact_normal =
                active_edges::fix_normal(v0, v1, v2, normal, active_edges, point_b, contact_normal, movement_direction);
        }

        // Convert to world space
        let mut result = ShapeCastResult::new(
            fraction,
            self.center_of_mass_transform2 * point_a,
            self.center_of_mass_transform2 * point_b,
            self.center_of_mass_transform2.multiply_3x3(contact_normal),
            back_facing,
            self.sub_shape_id1,
            sub_shape_id2,
            TransformedShape::get_body_id(self.collector.get_context()),
        );

        // Early out if this hit is deeper than the collector's early out value
        if fraction == 0.0 && -result.base.penetration_depth >= self.collector.get_early_out_fraction() {
            return;
        }

        // Gather faces
        if self.settings.base.collect_faces_mode == ECollectFacesMode::CollectFaces {
            // Get supporting face of shape 1
            let mut transform_1_to_2 = self.shape_cast.center_of_mass_start;
            transform_1_to_2.set_translation(transform_1_to_2.get_translation() + fraction * self.shape_cast.direction);
            self.shape_cast.shape.get_supporting_face(
                SubShapeID::default(),
                transform_1_to_2.multiply_3x3_transposed(-contact_normal),
                self.shape_cast.scale,
                self.center_of_mass_transform2 * transform_1_to_2,
                &mut result.base.shape1_face,
            );

            // When inside out, we need to swap the triangle winding
            let face = if self.scale_sign < 0.0 { [v0, v2, v1] } else { [v0, v1, v2] };
            result.base.shape2_face = face.into_iter().map(|v| self.center_of_mass_transform2 * v).collect();
        }

        self.collector.add_hit(&result);
    }
}
