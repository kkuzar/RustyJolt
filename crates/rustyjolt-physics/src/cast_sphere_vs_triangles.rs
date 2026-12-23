// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::scale_helpers::is_inside_out;
use crate::*;
use rustyjolt_geometry::closest_point::{get_bary_centric_coordinates_triangle, get_closest_point_on_triangle};
use rustyjolt_geometry::ray_sphere;
use rustyjolt_math::{Mat44, Vec3, difference_of_products, sign, square, std_min};

/// Casts a sphere against one or more triangles.
///
/// The public fields are protected in C++: the code that walks through a mesh or a height field needs them to skip triangles.
pub struct CastSphereVsTriangles<'a, 'c> {
    /// Receives the hits.
    pub collector: &'a mut CastShapeCollector<'c>,
    /// The scale of the triangles.
    pub scale: Vec3,
    /// The center of the sphere at the start.
    pub start: Vec3,
    /// The direction and length of the cast.
    pub direction: Vec3,
    /// The radius of the sphere with its scale and the extra convex radius.
    pub radius: f32,
    settings: &'a ShapeCastSettings,
    center_of_mass_transform2: Mat44,
    sub_shape_id1: SubShapeID,
    /// -1 if the triangles are inside out, 1 if not.
    scale_sign: f32,
}

impl<'a, 'c> CastSphereVsTriangles<'a, 'c> {
    /// `shape_cast` is the cast of `sphere`. See [`CastConvexVsTriangles::new`] for the other parameters.
    pub fn new(
        sphere: &SphereShape,
        shape_cast: &ShapeCast,
        settings: &'a ShapeCastSettings,
        scale: Vec3,
        center_of_mass_transform2: Mat44,
        id1: SubShapeIDCreator,
        collector: &'a mut CastShapeCollector<'c>,
    ) -> Self {
        Self {
            collector,
            scale,
            start: shape_cast.center_of_mass_start.get_translation(),
            direction: shape_cast.direction,
            radius: sphere.get_radius() * shape_cast.scale.get_x().abs() + settings.extra_convex_radius,
            settings,
            center_of_mass_transform2,
            sub_shape_id1: id1.get_id(),
            scale_sign: if is_inside_out(scale) { -1.0 } else { 1.0 },
        }
    }

    // Note: We don't gather faces here because that's only useful if both shapes have a face. Since the sphere always has
    // only 1 contact point, the manifold is always a point.
    fn add_hit(
        &mut self,
        back_facing: bool,
        sub_shape_id2: SubShapeID,
        fraction: f32,
        contact_point_a: Vec3,
        contact_point_b: Vec3,
        contact_normal: Vec3,
    ) {
        // Before the calculation: the call would make the compiler save all vectors
        let body_id2 = TransformedShape::get_body_id(self.collector.get_context());
        let result = ShapeCastResult::new(
            fraction,
            self.center_of_mass_transform2 * (self.start + contact_point_a),
            self.center_of_mass_transform2 * (self.start + contact_point_b),
            self.center_of_mass_transform2.multiply_3x3(contact_normal),
            back_facing,
            self.sub_shape_id1,
            sub_shape_id2,
            body_id2,
        );
        self.collector.add_hit(&result);
    }

    fn add_hit_with_active_edge_detection(
        &mut self,
        [v0, v1, v2]: [Vec3; 3],
        back_facing: bool,
        triangle_normal: Vec3,
        active_edges: u8,
        sub_shape_id2: SubShapeID,
        fraction: f32,
        contact_point_a: Vec3,
        contact_point_b: Vec3,
        mut contact_normal: Vec3,
    ) {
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
            contact_normal = active_edges::fix_normal(
                v0,
                v1,
                v2,
                normal,
                active_edges,
                contact_point_b,
                contact_normal,
                movement_direction,
            );
        }

        self.add_hit(back_facing, sub_shape_id2, fraction, contact_point_a, contact_point_b, contact_normal);
    }

    /// Casts the sphere against a triangle. See [`CollideConvexVsTriangles::collide`] for the parameters.
    #[inline]
    pub fn cast(&mut self, v0: Vec3, v1: Vec3, v2: Vec3, active_edges: u8, sub_shape_id2: SubShapeID) {
        // Scale triangle and make it relative to the start of the cast
        let v0 = self.scale * v0 - self.start;
        let v1 = self.scale * v1 - self.start;
        let v2 = self.scale * v2 - self.start;

        // Calculate triangle normal
        let mut triangle_normal = self.scale_sign * (v1 - v0).cross(v2 - v0);
        let triangle_normal_len = triangle_normal.length();
        let triangle_degenerate = triangle_normal_len < 1.0e-6;
        if !triangle_degenerate {
            triangle_normal /= triangle_normal_len;
        }

        // Backface check
        let normal_dot_direction = triangle_normal.dot(self.direction);
        let back_facing = normal_dot_direction > 0.0;
        if self.settings.back_face_mode_triangles == EBackFaceMode::IgnoreBackFaces && back_facing {
            return;
        }

        let normal = (&triangle_normal, triangle_degenerate, normal_dot_direction);
        self.cast_front_facing(&[v0, v1, v2], normal, active_edges, sub_shape_id2);
    }

    /// The rest of [`Self::cast`] after the test for the back of the triangle.
    #[inline(never)]
    fn cast_front_facing(
        &mut self,
        &[v0, v1, v2]: &[Vec3; 3],
        (&triangle_normal, triangle_degenerate, normal_dot_direction): (&Vec3, bool, f32),
        active_edges: u8,
        sub_shape_id2: SubShapeID,
    ) {
        // Before the calculation: the call would make the compiler save all vectors
        let early_out_fraction = self.collector.get_early_out_fraction();
        let (direction, radius) = (self.direction, self.radius);
        let back_facing = normal_dot_direction > 0.0;

        // Test if distance between the sphere and plane of triangle is smaller or equal than the radius.
        // For a degenerate triangle, we cannot test a hit against the triangle plane, so we check only if there is an
        // initial collision
        if v0.dot(triangle_normal).abs() <= radius || triangle_degenerate {
            // Check if the sphere intersects at the start of the cast
            let (q, _) = get_closest_point_on_triangle::<false>(v0, v1, v2);
            let q_len_sq = q.length_sq();
            if q_len_sq <= square(radius) {
                // Early out if this hit is deeper than the collector's early out value
                let q_len = q_len_sq.sqrt();
                let penetration_depth = radius - q_len;
                if -penetration_depth >= early_out_fraction {
                    return;
                }

                // Generate contact point
                let contact_normal = if q_len > 0.0 { q / q_len } else { Vec3::axis_y() };
                self.add_hit_with_active_edge_detection(
                    [v0, v1, v2],
                    back_facing,
                    triangle_normal,
                    active_edges,
                    sub_shape_id2,
                    0.0,
                    q + contact_normal * penetration_depth,
                    q,
                    contact_normal,
                );
                return;
            }
        } else {
            // Check if cast is not parallel to the plane of the triangle
            let abs_normal_dot_direction = normal_dot_direction.abs();
            if abs_normal_dot_direction > 1.0e-6 {
                // Calculate the point on the sphere that will hit the triangle's plane first and calculate a fraction where
                // it will do so
                let d = sign(normal_dot_direction) * radius * triangle_normal;
                let plane_intersection = (v0 - d).dot(triangle_normal) / normal_dot_direction;

                // Check if sphere will hit in the interval that we're interested in
                if plane_intersection * abs_normal_dot_direction < -radius // Sphere hits the plane before the sweep
                    || plane_intersection >= early_out_fraction
                // Sphere hits the plane after the sweep / early out fraction
                {
                    return;
                }

                // We can only report an interior hit if we're hitting the plane during our sweep and not before
                if plane_intersection >= 0.0 {
                    // Calculate the point of contact on the plane
                    let p = d + plane_intersection * direction;

                    // Check if this is an interior point
                    let (valid, u, v, w) = get_bary_centric_coordinates_triangle(v0 - p, v1 - p, v2 - p);
                    if valid && u >= 0.0 && v >= 0.0 && w >= 0.0 {
                        // Interior point, we found the collision point. We don't need to check active edges.
                        let normal = if back_facing { triangle_normal } else { -triangle_normal };
                        self.add_hit(back_facing, sub_shape_id2, plane_intersection, p, p, normal);
                        return;
                    }
                }
            }
        }

        // Test 3 edges
        let mut fraction = ray_cylinder(direction, v0, v1, radius);
        fraction = std_min(fraction, ray_cylinder(direction, v1, v2, radius));
        fraction = std_min(fraction, ray_cylinder(direction, v2, v0, radius));

        // Test 3 vertices
        fraction = std_min(fraction, ray_sphere(Vec3::zero(), direction, v0, radius));
        fraction = std_min(fraction, ray_sphere(Vec3::zero(), direction, v1, radius));
        fraction = std_min(fraction, ray_sphere(Vec3::zero(), direction, v2, radius));

        // Check if we have a collision. NaN is no hit: a triangle of a wrong file can be so large that the numbers overflow
        debug_assert!(fraction >= 0.0 || fraction.is_nan());
        if fraction < early_out_fraction {
            // Calculate the center of the sphere at the point of contact
            let p = fraction * direction;

            // Get contact point and normal
            let (q, _) = get_closest_point_on_triangle::<false>(v0 - p, v1 - p, v2 - p);
            // The distance between p and the triangle should be the radius, but for very long casts, floating point accuracy
            // can become low enough so that p is on the plane and q is zero.
            // For a degenerate triangle we don't have a triangle normal, so we fall back to the cast direction
            let contact_normal = q.normalized_or(if triangle_degenerate {
                direction
            } else if back_facing {
                triangle_normal
            } else {
                -triangle_normal
            });
            let contact_point_ab = p + q;
            self.add_hit_with_active_edge_detection(
                [v0, v1, v2],
                back_facing,
                triangle_normal,
                active_edges,
                sub_shape_id2,
                fraction,
                contact_point_ab,
                contact_point_ab,
                contact_normal,
            );
        }
    }
}

/// The fraction where a ray from the origin hits a cylinder without caps from `cylinder_a` to `cylinder_b`, or
/// [`f32::MAX`].
///
/// This is a simplified version of the ray cylinder test from: Real Time Collision Detection - Christer Ericson, Chapter
/// 5.3.7, page 194-197. Some conditions have been removed as we're not interested in hitting the caps of the cylinder.
#[inline(always)]
fn ray_cylinder(ray_direction: Vec3, cylinder_a: Vec3, cylinder_b: Vec3, radius: f32) -> f32 {
    // Calculate cylinder axis
    let axis = cylinder_b - cylinder_a;

    // Make ray start relative to cylinder side A (moving cylinder A to the origin)
    let start = -cylinder_a;

    // Test if segment is fully on the A side of the cylinder
    let start_dot_axis = start.dot(axis);
    let direction_dot_axis = ray_direction.dot(axis);
    let end_dot_axis = start_dot_axis + direction_dot_axis;
    if start_dot_axis < 0.0 && end_dot_axis < 0.0 {
        return f32::MAX;
    }

    // Test if segment is fully on the B side of the cylinder
    let axis_len_sq = axis.length_sq();
    if start_dot_axis > axis_len_sq && end_dot_axis > axis_len_sq {
        return f32::MAX;
    }

    // Calculate a, b and c, the factors for quadratic equation
    // We're basically solving the ray: x = start + direction * t
    // The closest point to x on the segment A B is: w = (x . axis) * axis / (axis . axis)
    // The distance between x and w should be radius: (x - w) . (x - w) = radius^2
    // Solving this gives the following:
    let a = axis_len_sq * ray_direction.length_sq() - square(direction_dot_axis);
    if a.abs() < 1.0e-6 {
        // Segment runs parallel to cylinder axis, stop processing, we will either hit at fraction = 0 or we'll hit a vertex
        return f32::MAX;
    }
    // should be multiplied by 2, instead we'll divide a and c by 2 when we solve the quadratic equation
    let b = axis_len_sq * start.dot(ray_direction) - direction_dot_axis * start_dot_axis;
    let c = axis_len_sq * (start.length_sq() - square(radius)) - square(start_dot_axis);
    // normally 4 * a * c but since both a and c need to be divided by 2 we lose the 4
    let det = difference_of_products(b, b, a, c);
    if det < 0.0 {
        return f32::MAX; // No solution to quadratic equation
    }

    // Solve fraction t where the ray hits the cylinder
    let t = -(b + det.sqrt()) / a; // normally divided by 2 * a but since a should be divided by 2 we lose the 2
    let hit_dot_axis = start_dot_axis + t * direction_dot_axis;
    // Intersection lies outside segment, or outside the end point of the cylinder: we will possibly hit a vertex
    if t < 0.0 || hit_dot_axis < 0.0 || t > 1.0 || hit_dot_axis > axis_len_sq {
        return f32::MAX;
    }
    t
}
