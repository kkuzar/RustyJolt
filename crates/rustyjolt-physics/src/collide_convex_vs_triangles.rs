// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::scale_helpers::is_inside_out;
use crate::*;
use rustyjolt_geometry::*;
use rustyjolt_math::{Mat44, Vec3, std_min};

/// Collides a convex shape with one or more triangles.
///
/// The public fields are protected in C++: the code that walks through a mesh or a height field needs them to skip triangles.
pub struct CollideConvexVsTriangles<'a, 'c> {
    /// Receives the hits.
    pub collector: &'a mut CollideShapeCollector<'c>,
    /// The scale of the triangles.
    pub scale2: Vec3,
    /// The bounding box of the shape with the maximum separation distance, in the space of the triangles.
    pub bounds_of1_in_space_of2: AABox,
    settings: &'a CollideShapeSettings,
    shape1: &'a Shape,
    scale1: Vec3,
    transform1: Mat44,
    transform_2_to_1: Mat44,
    bounds_of1: AABox,
    sub_shape_id1: SubShapeID,
    /// -1 if the triangles are inside out, 1 if not.
    scale_sign2: f32,
    /// The memory for the support functions, until they exist.
    buffer_ex_convex_radius: Option<&'a mut SupportBuffer>,
    buffer_inc_convex_radius: Option<&'a mut SupportBuffer>,
    shape1_ex_convex_radius: Option<ConvexSupport<'a>>,
    shape1_inc_convex_radius: Option<ConvexSupport<'a>>,
}

impl<'a, 'c> CollideConvexVsTriangles<'a, 'c> {
    /// The scales are in the local space of the shape and of the triangles. The transforms bring the center of mass of the
    /// shape and the triangles to world space. The last parameter is memory for the support functions, see [`SupportBuffer`].
    pub fn new(
        shape1: &'a Shape,
        scale1: Vec3,
        scale2: Vec3,
        center_of_mass_transform1: Mat44,
        center_of_mass_transform2: Mat44,
        sub_shape_id1: SubShapeID,
        settings: &'a CollideShapeSettings,
        collector: &'a mut CollideShapeCollector<'c>,
        [buffer_ex_convex_radius, buffer_inc_convex_radius]: &'a mut [SupportBuffer; 2],
    ) -> Self {
        debug_assert!(shape1.get_type() == EShapeType::Convex);

        // Get transforms
        let inverse_transform2 = center_of_mass_transform2.inversed_rotation_translation();
        let transform1_to_2 = inverse_transform2 * center_of_mass_transform1;

        // Calculate bounds
        let mut bounds_of1 = shape1.get_local_bounds().scaled(scale1);
        bounds_of1.expand_by(Vec3::replicate(settings.max_separation_distance));

        Self {
            collector,
            scale2,
            bounds_of1_in_space_of2: bounds_of1.transformed(transform1_to_2),
            settings,
            shape1,
            scale1,
            transform1: center_of_mass_transform1,
            transform_2_to_1: transform1_to_2.inversed_rotation_translation(),
            bounds_of1,
            sub_shape_id1,
            scale_sign2: if is_inside_out(scale2) { -1.0 } else { 1.0 },
            buffer_ex_convex_radius: Some(buffer_ex_convex_radius),
            buffer_inc_convex_radius: Some(buffer_inc_convex_radius),
            shape1_ex_convex_radius: None,
            shape1_inc_convex_radius: None,
        }
    }

    /// Collides the shape with a triangle, whose vertices are counter clockwise.
    ///
    /// The bits of `active_edges` are the edges v0-v1, v1-v2 and v2-v0. An edge is not active when it is connected to
    /// another triangle in such a way that nothing can collide with it.
    #[inline]
    pub fn collide(&mut self, v0: Vec3, v1: Vec3, v2: Vec3, active_edges: u8, sub_shape_id2: SubShapeID) {
        let triangle = [v0, v1, v2];
        if !self.is_outside_bounds(&triangle) {
            self.collide_close(&triangle, active_edges, sub_shape_id2);
        }
    }

    /// Tests if all vertices of a triangle are beyond one side of the shape box. With NaN it can miss that, never the opposite.
    ///
    /// Most triangles of a mesh stop here, so this comes before the normal, unlike in C++. It has its own copy of the
    /// vertices: the compiler makes slower code when it shares them with the calculation of the normal.
    #[inline(always)]
    fn is_outside_bounds(&self, triangle: &[Vec3; 3]) -> bool {
        let [v0, v1, v2] = self.to_space_of_1(triangle);
        let (min, max) = (Lanes::from(self.bounds_of1.min), Lanes::from(self.bounds_of1.max));
        let above = max.less(v0) & max.less(v1) & max.less(v2);
        let below = v0.less(min) & v1.less(min) & v2.less(min);
        (above | below) & 0b111 != 0
    }

    /// Scales a triangle and transforms it to the space of 1: `transform_2_to_1 * (scale2 * v)`, on whole lanes for speed.
    #[inline(always)]
    fn to_space_of_1(&self, triangle: &[Vec3; 3]) -> [Lanes; 3] {
        let (matrix, scale) = (Columns::from(self.transform_2_to_1), Lanes::from(self.scale2));
        let translation = Lanes::from(self.transform_2_to_1.get_translation());
        triangle.map(|v| matrix.multiply_3x3(scale * Lanes::from(v)) + translation)
    }

    /// The rest of [`Self::collide`] for a triangle that can touch the shape. It is another function, because most triangles
    /// do not get here.
    #[inline(never)]
    fn collide_close(&mut self, triangle: &[Vec3; 3], active_edges: u8, sub_shape_id2: SubShapeID) {
        // Scale triangle and transform it to the space of 1
        let [v0, v1, v2] = self.to_space_of_1(triangle).map(Vec3::from);

        // Calculate triangle normal
        let triangle_normal = self.scale_sign2 * (v1 - v0).cross(v2 - v0);

        // Backface check
        let back_facing = triangle_normal.dot(v0) > 0.0;
        if self.settings.back_face_mode == EBackFaceMode::IgnoreBackFaces && back_facing {
            return;
        }

        // The early test was exact, unless there is NaN
        if (v0 + v1 + v2).is_nan() {
            let mut triangle_bbox = AABox::from_two_points(v0, v1);
            triangle_bbox.encapsulate(v2);
            if !triangle_bbox.overlaps(&self.bounds_of1) {
                return;
            }
        }

        // Create triangle support function
        let triangle = TriangleConvexSupport([v0, v1, v2]);

        // Note: As we don't remember the penetration axis from the last iteration, and it is likely that the shape (A) we're
        // colliding the triangle (B) against is in front of the triangle, and the penetration axis is the shortest distance
        // along to push B out of collision, we use the inverse of the triangle normal as an initial penetration axis. This
        // has been seen to improve performance by approx. 5% over using a fixed axis like (1, 0, 0).
        let triangle_degenerate = triangle_normal.is_near_zero(1.0e-12);
        let mut penetration_axis = if triangle_degenerate { Vec3::axis_y() } else { -triangle_normal };

        // Get the support function
        if let Some(buffer) = self.buffer_ex_convex_radius.take() {
            self.shape1_ex_convex_radius =
                self.shape1.get_support_function(ESupportMode::ExcludeConvexRadius, buffer, self.scale1);
        }
        let Some(support1) = &self.shape1_ex_convex_radius else { return };

        // Perform GJK step
        let mut max_separation_distance = self.settings.max_separation_distance;
        let mut pen_depth = EPAPenetrationDepth::default();
        let (radius, tolerance) =
            (support1.get_convex_radius() + max_separation_distance, self.settings.base.collision_tolerance);
        let axis = &mut penetration_axis;
        // A box has GJK of its own, without the choice of the support function in each step
        let status = match support1 {
            ConvexSupport::Box { bounds, .. } => {
                pen_depth.get_penetration_depth_step_gjk(bounds, radius, &triangle, 0.0, tolerance, axis)
            }
            _ => pen_depth.get_penetration_depth_step_gjk(support1, radius, &triangle, 0.0, tolerance, axis),
        };
        let (mut point1, mut point2) = match status {
            PenetrationStatus::Colliding(point1, point2) => (point1, point2),
            PenetrationStatus::NotColliding => return,
            PenetrationStatus::Indeterminate => {
                // We know we're overlapping at this point, so we can set the max separation distance to 0.
                // Numerically it is possible that GJK finds that the shapes are overlapping but EPA finds that they're
                // separated. In order to avoid this, we clamp the max separation distance to 1 so that we don't excessively
                // inflate the shape, but we still inflate it enough to avoid the case where EPA misses the collision.
                max_separation_distance = std_min(max_separation_distance, 1.0);

                let axis = &mut penetration_axis;
                let Some(points) = self.collide_deep(&pen_depth, &triangle, max_separation_distance, axis) else {
                    return;
                };
                points
            }
        };

        // Check if the penetration is bigger than the early out fraction
        let penetration_depth = (point2 - point1).length() - max_separation_distance;
        if -penetration_depth >= self.collector.get_early_out_fraction() {
            return;
        }

        // Correct point1 for the added separation distance
        let penetration_axis_len = penetration_axis.length();
        if penetration_axis_len > 0.0 {
            point1 -= penetration_axis * (max_separation_distance / penetration_axis_len);
        }

        // Check if we have enabled active edge detection
        if self.settings.base.active_edge_mode == EActiveEdgeMode::CollideOnlyWithActive
            && active_edges != 0b111
            // Shouldn't take triangle normal if it's degenerate
            && !triangle_degenerate
        {
            // Convert the active edge velocity hint to local space
            let movement_direction =
                self.transform1.multiply_3x3_transposed(self.settings.base.active_edge_movement_direction);

            // Update the penetration axis to account for active edges
            // Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
            let normal = if back_facing { triangle_normal } else { -triangle_normal };
            penetration_axis = active_edges::fix_normal(
                v0,
                v1,
                v2,
                normal,
                active_edges,
                point2,
                penetration_axis,
                movement_direction,
            );
        }

        // Convert to world space
        point1 = self.transform1 * point1;
        point2 = self.transform1 * point2;
        let mut result = CollideShapeResult::new(
            point1,
            point2,
            self.transform1.multiply_3x3(penetration_axis),
            penetration_depth,
            self.sub_shape_id1,
            sub_shape_id2,
            TransformedShape::get_body_id(self.collector.get_context()),
        );

        // Gather faces
        if self.settings.base.collect_faces_mode == ECollectFacesMode::CollectFaces {
            self.shape1.get_supporting_face(
                SubShapeID::default(),
                -penetration_axis,
                self.scale1,
                self.transform1,
                &mut result.shape1_face,
            );

            // When inside out, we need to swap the triangle winding
            let face = if self.scale_sign2 < 0.0 { [v0, v2, v1] } else { [v0, v1, v2] };
            result.shape2_face = face.into_iter().map(|v| self.transform1 * v).collect();
        }

        self.collector.add_hit(&result);
    }

    /// The expensive EPA step. It is another function, because the memory of EPA makes a large stack frame.
    #[inline(never)]
    fn collide_deep(
        &mut self,
        pen_depth: &EPAPenetrationDepth,
        triangle: &TriangleConvexSupport,
        max_separation_distance: f32,
        penetration_axis: &mut Vec3,
    ) -> Option<(Vec3, Vec3)> {
        // Get the support function
        if let Some(buffer) = self.buffer_inc_convex_radius.take() {
            self.shape1_inc_convex_radius =
                self.shape1.get_support_function(ESupportMode::IncludeConvexRadius, buffer, self.scale1);
        }
        let support1 = self.shape1_inc_convex_radius.as_ref()?;

        pen_depth.get_penetration_depth_step_epa(
            &AddConvexRadius { object: support1, radius: max_separation_distance },
            triangle,
            self.settings.base.penetration_tolerance,
            penetration_axis,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision_collector::AllHitCollisionCollector;
    use rustyjolt_math::Quat;

    #[test]
    fn the_early_test_never_rejects_a_triangle_that_overlaps() {
        let shape = Shape::from(BoxShape::new(Vec3::new(0.5, 0.4, 0.6), 0.05, None).unwrap());
        let settings = CollideShapeSettings::default();
        let mut collector = AllHitCollisionCollector::default();
        let mut buffers = Default::default();
        let transform =
            Mat44::rotation_translation(Quat::new(0.1, 0.2, 0.05, 1.0).normalized(), Vec3::new(0.1, 0.0, 0.2));
        let (one, id) = (Vec3::one(), SubShapeID::default());
        let collider = CollideConvexVsTriangles::new(
            &shape,
            one,
            one,
            transform,
            Mat44::identity(),
            id,
            &settings,
            &mut collector,
            &mut buffers,
        );

        // All triangles with these values as coordinates, in 2 of the 3 axes for each vertex
        let values = [-3.0, -0.3, 0.0, 0.3, 3.0, f32::NAN];
        let vertices: Vec<Vec3> = values
            .iter()
            .flat_map(|&x| values.map(|y| [Vec3::new(x, y, 0.1), Vec3::new(y, 0.1, x)]))
            .flatten()
            .collect();
        let (mut num_outside, mut num_overlaps) = (0, 0);
        for &v0 in &vertices {
            for &v1 in &vertices {
                for &v2 in &vertices {
                    let triangle = [v0, v1, v2];
                    let [a, b, c] = triangle.map(|v| collider.transform_2_to_1 * (one * v));
                    let mut bounds = AABox::from_two_points(a, b);
                    bounds.encapsulate(c);
                    let overlaps = bounds.overlaps(&collider.bounds_of1);
                    let outside = collider.is_outside_bounds(&triangle);
                    assert!(!(outside && overlaps), "{triangle:?}");
                    assert!(outside || overlaps || triangle.iter().any(|v| v.is_nan()), "{triangle:?}");
                    num_outside += u32::from(outside);
                    num_overlaps += u32::from(overlaps);
                }
            }
        }
        assert!(num_outside > 1000 && num_overlaps > 1000);
    }

    /// The hits of a triangle with a box, without rotation or translation.
    fn collide(half_extent: Vec3, settings: &CollideShapeSettings, [v0, v1, v2]: [Vec3; 3]) -> usize {
        let shape = Shape::from(BoxShape::new(half_extent, 0.05, None).unwrap());
        let mut collector = AllHitCollisionCollector::default();
        let mut buffers = Default::default();
        let (one, identity, id) = (Vec3::one(), Mat44::identity(), SubShapeID::default());
        CollideConvexVsTriangles::new(&shape, one, one, identity, identity, id, settings, &mut collector, &mut buffers)
            .collide(v0, v1, v2, 0b111, id);
        collector.hits.len()
    }

    #[test]
    fn a_triangle_that_touches_a_side_is_not_outside() {
        let shape = Shape::from(BoxShape::new(Vec3::new(0.5, 0.4, 0.6), 0.05, None).unwrap());
        let settings = CollideShapeSettings::default();
        let mut collector = AllHitCollisionCollector::default();
        let mut buffers = Default::default();
        let (one, identity, id) = (Vec3::one(), Mat44::identity(), SubShapeID::default());
        let collider = CollideConvexVsTriangles::new(
            &shape,
            one,
            one,
            identity,
            identity,
            id,
            &settings,
            &mut collector,
            &mut buffers,
        );
        for axis in 0..3 {
            let (min, max) = (collider.bounds_of1.min[axis], collider.bounds_of1.max[axis]);
            for (touching, beyond) in [(min, min.next_down()), (max, max.next_up())] {
                let triangle = |distance: f32| {
                    [(-0.1, -0.1), (0.1, -0.1), (0.0, 0.1)].map(|(a, b)| {
                        let mut v = [a; 3];
                        (v[axis], v[(axis + 1) % 3]) = (distance, b);
                        Vec3::new(v[0], v[1], v[2])
                    })
                };
                assert!(!collider.is_outside_bounds(&triangle(touching)), "axis {axis} at {touching}");
                assert!(collider.is_outside_bounds(&triangle(beyond)), "axis {axis} at {beyond}");
            }
        }
    }

    #[test]
    fn the_box_decides_when_the_first_vertex_is_nan() {
        // The minimum and maximum of C++ ignore this vertex, so the others alone are the box of the triangle. They are so
        // close to the shape that GJK finds a hit for some of them, because it rounds differently
        for i in 1..200 {
            let half_extent = Vec3::new(1.0, 0.1 + 0.01 * i as f32, 1.0);
            let settings = CollideShapeSettings { max_separation_distance: 0.1, ..Default::default() };
            let y = (half_extent.get_y() + settings.max_separation_distance).next_up();
            let (v1, v2) = (Vec3::new(0.1, y, 0.0), Vec3::new(0.0, y, 0.1));
            assert_eq!(collide(half_extent, &settings, [Vec3::nan(), v1, v2]), 0, "{half_extent:?}");
        }
    }
}
