// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::epa_convex_hull_builder::{EPAConvexHullBuilder, MAX_POINTS, SupportPoint};
use crate::{AddConvexRadius, CastShapeHit, GJKClosestPoint, Support, TransformedConvexObject};
use rustyjolt_math::{Mat44, Vec3, degrees_to_radians, square, std_min};
use std::cell::Cell;

const MAX_POINTS_TO_INCLUDE_ORIGIN_IN_HULL: usize = 32;

/// Implementation of Expanding Polytope Algorithm as described in:
///
/// Proximity Queries and Penetration Depth Computation on 3D Game Objects - Gino van den Bergen
///
/// The implementation of this algorithm does not completely follow the article, instead of splitting
/// triangles at each edge as in fig. 7 in the article, we build a convex hull (removing any triangles that
/// are facing the new point, thereby avoiding the problem of getting really oblong triangles as mentioned in
/// the article).
///
/// The algorithm roughly works like:
///
/// - Start with a simplex of the Minkowski sum (difference) of two objects that was calculated by GJK
/// - This simplex should contain the origin (or else GJK would have reported: no collision)
/// - In cases where the simplex consists of 1 - 3 points, find some extra support points (of the Minkowski sum) to get
///   to at least 4 points
/// - Convert this into a convex hull with non-zero volume (which includes the origin)
/// - A: Calculate the closest point to the origin for all triangles of the hull and take the closest one
/// - Calculate a new support point (of the Minkowski sum) in this direction and add this point to the convex hull
/// - This will remove all faces that are facing the new point and will create new triangles to fill up the hole
/// - Loop to A until no closer point found
/// - The closest point indicates the position / direction of least penetration
#[derive(Clone, Debug, Default)]
pub struct EPAPenetrationDepth {
    /// The GJK algorithm, used to start the EPA algorithm
    gjk: GJKClosestPoint,
}

/// The result of [`EPAPenetrationDepth::get_penetration_depth_step_gjk`]. C++ calls it `EStatus`.
#[derive(Clone, Copy, Debug)]
pub enum PenetrationStatus {
    /// The objects don't collide.
    NotColliding,
    /// The objects penetrate. The points on A and on B have the least amount of penetration.
    Colliding(Vec3, Vec3),
    /// The objects penetrate further than the convex radius. In this case you need to call
    /// [`EPAPenetrationDepth::get_penetration_depth_step_epa`] to get the actual penetration depth.
    Indeterminate,
}

/// The support points for the EPA algorithm.
struct SupportPoints {
    points: [SupportPoint; MAX_POINTS],
    size: usize,
}

/// The memory of the EPA step. C++ has it on the stack without a value; to clear these 24 KB for each call would take as
/// long as a typical EPA run. So each thread keeps the memory of its last call. No result depends on what is in it.
struct Memory {
    support_points: SupportPoints,
    hull: EPAConvexHullBuilder,
}

thread_local! {
    static MEMORY: Cell<Option<Box<Memory>>> = const { Cell::new(None) };
}

impl Default for Memory {
    fn default() -> Self {
        Self {
            support_points: SupportPoints { points: [SupportPoint::default(); MAX_POINTS], size: 0 },
            hull: EPAConvexHullBuilder::default(),
        }
    }
}

impl SupportPoints {
    #[inline(always)]
    fn push(&mut self, point: SupportPoint) {
        self.points[self.size] = point;
        self.size += 1;
    }

    /// Adds the support point of A - B in `direction` and returns its position and index.
    #[inline(always)]
    fn add(&mut self, a: &impl Support, b: &impl Support, direction: Vec3) -> (Vec3, u8) {
        // Get support point of the minkowski sum A - B
        let p = a.get_support(direction);
        let q = b.get_support(-direction);
        let y = p - q;

        // Store new point
        self.push(SupportPoint { y, p, q });
        (y, (self.size - 1) as u8)
    }
}

impl EPAPenetrationDepth {
    /// Calculates penetration depth between two objects, first step of two (the GJK step). The objects are without
    /// their convex radius.
    ///
    /// - `tolerance`: Minimal distance before A and B are considered colliding.
    /// - `v`: Pass in the previously returned value or (1, 0, 0), not zero. On return this is the direction to move B
    ///   out of collision along the shortest path (magnitude is meaningless).
    pub fn get_penetration_depth_step_gjk(
        &mut self,
        a_excluding_convex_radius: &impl Support,
        convex_radius_a: f32,
        b_excluding_convex_radius: &impl Support,
        convex_radius_b: f32,
        tolerance: f32,
        v: &mut Vec3,
    ) -> PenetrationStatus {
        // Don't supply a zero v, we only want to get points on the hull of the Minkowsky sum and not internal points.
        //
        // Note that if the assert below triggers, it is very likely that you have a MeshShape that contains a
        // degenerate triangle (e.g. a sliver). Go up a couple of levels in the call stack to see if we're indeed
        // testing a triangle and if it is degenerate. If this is the case then fix the triangles you supply to the
        // MeshShape.
        debug_assert!(!v.is_near_zero(1.0e-12));

        // Get closest points
        let combined_radius = convex_radius_a + convex_radius_b;
        let combined_radius_sq = combined_radius * combined_radius;
        let (closest_points_dist_sq, point_a, point_b) = self.gjk.get_closest_points(
            a_excluding_convex_radius,
            b_excluding_convex_radius,
            tolerance,
            combined_radius_sq,
            v,
        );
        if closest_points_dist_sq > combined_radius_sq {
            PenetrationStatus::NotColliding
        } else if closest_points_dist_sq > 0.0 {
            // Collision within convex radius, adjust points for convex radius
            let v_len = closest_points_dist_sq.sqrt(); // get_closest_points returns |v|^2 when return value < f32::MAX
            PenetrationStatus::Colliding(
                point_a + *v * (convex_radius_a / v_len),
                point_b - *v * (convex_radius_b / v_len),
            )
        } else {
            PenetrationStatus::Indeterminate
        }
    }

    /// Calculates penetration depth between two objects, second step (the EPA step). The objects are with their convex
    /// radius.
    ///
    /// - `tolerance`: A factor that determines the accuracy of the result. If the change of the squared distance is
    ///   less than `tolerance * current_penetration_depth^2` the algorithm will terminate. Should be bigger or equal to
    ///   `f32::EPSILON`.
    /// - `v`: Becomes the direction to move B out of collision along the shortest path (magnitude is meaningless).
    ///
    /// Returns the points on A and on B that have the least amount of penetration, or `None` if the objects don't
    /// collide.
    pub fn get_penetration_depth_step_epa(
        &self,
        a_including_convex_radius: &impl Support,
        b_including_convex_radius: &impl Support,
        tolerance: f32,
        v: &mut Vec3,
    ) -> Option<(Vec3, Vec3)> {
        // A support function that calls this function finds no memory, and gets its own
        let mut memory = MEMORY.take().unwrap_or_default();
        let hit = self.expand_polytope(&mut memory, a_including_convex_radius, b_including_convex_radius, tolerance, v);
        MEMORY.set(Some(memory));
        hit
    }

    fn expand_polytope(
        &self,
        memory: &mut Memory,
        a: &impl Support,
        b: &impl Support,
        tolerance: f32,
        v: &mut Vec3,
    ) -> Option<(Vec3, Vec3)> {
        // Check that the tolerance makes sense (smaller value than this will just result in needless iterations)
        debug_assert!(tolerance >= f32::EPSILON);

        let Memory { support_points, hull } = memory;

        // Fetch the simplex from GJK algorithm
        let (y, p, q) = self.gjk.get_closest_points_simplex();
        support_points.size = 0;
        for i in 0..y.len() {
            support_points.push(SupportPoint { y: y[i], p: p[i], q: q[i] });
        }

        // Fill up the amount of support points to 4
        match y.len() {
            // GJK stopped at once because the input is not finite or overflows. C++ reads memory that has no value here.
            0 => return None,
            1 => {
                // 1 vertex, which must be at the origin, which is useless for our purpose
                support_points.size = 0;

                // Add support points in 4 directions to form a tetrahedron around the origin
                support_points.add(a, b, Vec3::new(0.0, 1.0, 0.0));
                support_points.add(a, b, Vec3::new(-1.0, -1.0, -1.0));
                support_points.add(a, b, Vec3::new(1.0, -1.0, -1.0));
                support_points.add(a, b, Vec3::new(0.0, -1.0, 1.0));
            }
            2 => {
                // Two vertices, create 3 extra by taking perpendicular axis and rotating it around in 120 degree
                // increments
                let axis = (y[1] - y[0]).normalized();
                let rotation = Mat44::rotation_axis_angle(axis, degrees_to_radians(120.0));
                let dir1 = axis.get_normalized_perpendicular();
                let dir2 = rotation * dir1;
                let dir3 = rotation * dir2;
                support_points.add(a, b, dir1);
                support_points.add(a, b, dir2);
                support_points.add(a, b, dir3);
            }
            _ => (), // We already have enough points
        }

        // Create hull out of the initial points
        hull.initialize(0, 1, 2, &support_points.points);
        for i in 3..support_points.size {
            if let Some(t) = hull.find_facing_triangle(support_points.points[i].y) {
                // We can't recover from a failure to add a point to the hull because the old triangles have been
                // unlinked already. Assume no collision. This can happen if the shapes touch in 1 point (or plane) in
                // which case the hull is degenerate.
                if !hull.add_point(t, i as u8, f32::MAX, &support_points.points) {
                    return None;
                }
            }
        }

        // Loop until we are sure that the origin is inside the hull
        loop {
            // Get the next closest triangle
            let i = hull.peek_closest_triangle_in_queue();
            let t = hull.triangles[usize::from(i)];

            // Don't process removed triangles, just free them (because they're in a heap we don't remove them earlier
            // since we would have to rebuild the sorted heap)
            if t.removed {
                hull.pop_closest_triangle_from_queue();

                // If we run out of triangles, we couldn't include the origin in the hull so there must be very little
                // penetration and we report no collision.
                if !hull.has_next_triangle() {
                    return None;
                }

                hull.free_triangle(i);
                continue;
            }

            // If the closest to the triangle is zero or positive, the origin is in the hull and we can proceed to the
            // main algorithm
            if t.closest_len_sq >= 0.0 {
                break;
            }

            // Remove the triangle from the queue before we start adding new ones (which may result in a new closest
            // triangle at the front of the queue)
            hull.pop_closest_triangle_from_queue();

            // Add a support point to get the origin inside the hull
            let (w, new_index) = support_points.add(a, b, t.normal);

            // Add the point to the hull, if we fail we terminate and report no collision
            if !t.is_facing(w) || !hull.add_point(i, new_index, f32::MAX, &support_points.points) {
                return None;
            }

            // The triangle is facing the support point "w" and can now be safely removed
            hull.free_triangle(i);

            // If we run out of triangles or points, we couldn't include the origin in the hull so there must be very
            // little penetration and we report no collision.
            if !hull.has_next_triangle() || support_points.size >= MAX_POINTS_TO_INCLUDE_ORIGIN_IN_HULL {
                return None;
            }
        }

        // Current closest distance to origin
        let mut closest_dist_sq = f32::MAX;

        // Remember last good triangle
        let mut last = None;

        // If we want to flip the penetration depth
        let mut flip_v_sign = false;

        // Loop until closest point found
        while hull.has_next_triangle() && support_points.size < MAX_POINTS {
            // Get closest triangle to the origin
            let i = hull.pop_closest_triangle_from_queue();
            let t = hull.triangles[usize::from(i)];

            // Don't process removed triangles, just free them (because they're in a heap we don't remove them earlier
            // since we would have to rebuild the sorted heap)
            if t.removed {
                hull.free_triangle(i);
                continue;
            }

            // Check if next triangle is further away than closest point, we've found the closest point
            if t.closest_len_sq >= closest_dist_sq {
                break;
            }

            // Replace last good with this triangle
            if let Some((last, _)) = last {
                hull.free_triangle(last);
            }
            last = Some((i, t));

            // Add support point in direction of normal of the plane
            // Note that the article uses the closest point between the origin and plane, but this always has the exact
            // same direction as the normal (if the origin is behind the plane) and this way we do less calculations and
            // lose less precision
            let (w, new_index) = support_points.add(a, b, t.normal);

            // Project w onto the triangle normal
            let dot = t.normal.dot(w);

            // Check if we just found a separating axis. This can happen if the shape shrunk by convex radius and then
            // expanded by convex radius is bigger then the original shape due to inaccuracies in the shrinking process.
            if dot < 0.0 {
                return None;
            }

            // Get the distance squared (along normal) to the support point
            let dist_sq = square(dot) / t.normal.length_sq();

            // If the error became small enough, we've converged
            if dist_sq - t.closest_len_sq < t.closest_len_sq * tolerance {
                break;
            }

            // Keep track of the minimum distance
            closest_dist_sq = std_min(closest_dist_sq, dist_sq);

            // If the triangle thinks this point is not front facing, we've reached numerical precision and we're done
            if !t.is_facing(w) {
                break;
            }

            // Add point to hull
            if !hull.add_point(i, new_index, closest_dist_sq, &support_points.points) {
                break;
            }

            // If the hull is starting to form defects then we're reaching numerical precision and we have to stop
            if hull.new_triangles.iter().any(|&nt| hull.triangles[usize::from(nt)].is_facing_origin()) {
                // When the hull has defects it is possible that the origin has been classified on the wrong side of the
                // triangle so we do an additional check to see if the penetration in the -triangle normal direction is
                // smaller than the penetration in the triangle normal direction. If so we must flip the sign of the
                // penetration depth.
                let w2 = a.get_support(-t.normal) - b.get_support(t.normal);
                let dot2 = -t.normal.dot(w2);
                flip_v_sign = dot2 < dot;
                break;
            }
        }

        // Determine closest points, if there is no last triangle it means the hull was a plane so there's no
        // penetration
        let (_, last) = last?;

        // Calculate penetration by getting the vector from the origin to the closest point on the triangle:
        // distance = (centroid - origin) . normal / |normal|, closest = origin + distance * normal / |normal|
        *v = (last.centroid.dot(last.normal) / last.normal.length_sq()) * last.normal;

        // If penetration is near zero, treat this as a non collision since we cannot find a good normal
        if v.is_near_zero(1.0e-12) {
            return None;
        }

        // Check if we have to flip the sign of the penetration depth
        if flip_v_sign {
            *v = -*v;
        }

        // Use the barycentric coordinates for the closest point to the origin to find the contact points on A and B
        let [s0, s1, s2] = last.edge.map(|e| support_points.points[usize::from(e.start_idx)]);
        let (reference, other) = if last.lambda_relative_to_0 { (s0, s1) } else { (s1, s0) };
        let point = |p: fn(&SupportPoint) -> Vec3| {
            let origin = p(&reference);
            origin + last.lambda[0] * (p(&other) - origin) + last.lambda[1] * (p(&s2) - origin)
        };
        Some((point(|s| s.p), point(|s| s.q)))
    }

    /// Combines the GJK and EPA steps, see those for the parameters. This is less performant since you're providing all
    /// support functions in one go.
    pub fn get_penetration_depth(
        &mut self,
        a_excluding_convex_radius: &impl Support,
        a_including_convex_radius: &impl Support,
        convex_radius_a: f32,
        b_excluding_convex_radius: &impl Support,
        b_including_convex_radius: &impl Support,
        convex_radius_b: f32,
        collision_tolerance: f32,
        penetration_tolerance: f32,
        v: &mut Vec3,
    ) -> Option<(Vec3, Vec3)> {
        match self.get_penetration_depth_step_gjk(
            a_excluding_convex_radius,
            convex_radius_a,
            b_excluding_convex_radius,
            convex_radius_b,
            collision_tolerance,
            v,
        ) {
            PenetrationStatus::NotColliding => None,
            PenetrationStatus::Colliding(point_a, point_b) => Some((point_a, point_b)),
            PenetrationStatus::Indeterminate => self.get_penetration_depth_step_epa(
                a_including_convex_radius,
                b_including_convex_radius,
                penetration_tolerance,
                v,
            ),
        }
    }

    /// See [`GJKClosestPoint::set_continue_cast`].
    pub fn set_continue_cast(&mut self, continue_cast: bool) {
        self.gjk.set_continue_cast(continue_cast);
    }

    /// Finds the fraction, from 0 up to `max_lambda`, where object `a` hits object `b`. A starts at `start` and moves
    /// over `lambda * direction`. The convex radii are added on all sides of the objects.
    ///
    /// - `collision_tolerance`: The minimal distance between A and B before they are considered colliding.
    /// - `penetration_tolerance`: See `tolerance` of [`EPAPenetrationDepth::get_penetration_depth_step_epa`].
    /// - `return_deepest_point`: If the shapes are initially intersecting this determines if the EPA algorithm will run
    ///   to find the deepest point.
    ///
    /// The axis of the hit is the contact normal when the objects are touching or the penetration axis when the objects
    /// are penetrating at the start of the sweep (pointing from A to B, length will not be 1).
    pub fn cast_shape(
        &mut self,
        start: Mat44,
        direction: Vec3,
        collision_tolerance: f32,
        penetration_tolerance: f32,
        a: &impl Support,
        b: &impl Support,
        convex_radius_a: f32,
        convex_radius_b: f32,
        return_deepest_point: bool,
        max_lambda: f32,
    ) -> Option<CastShapeHit> {
        // First determine if there's a collision at all
        let mut hit = self.gjk.cast_shape_with_radius(
            start,
            direction,
            collision_tolerance,
            a,
            b,
            convex_radius_a,
            convex_radius_b,
            max_lambda,
        )?;

        // When our contact normal is too small, we don't have an accurate result
        let contact_normal_invalid = hit.axis.is_near_zero(square(collision_tolerance));

        if return_deepest_point
            && hit.lambda == 0.0 // Only when lambda = 0 we can have the bodies overlap
            // When no convex radius was provided we can never trust contact points at lambda = 0
            && (convex_radius_a + convex_radius_b == 0.0 || contact_normal_invalid)
        {
            // If we're initially intersecting, we need to run the EPA algorithm in order to find the deepest contact
            // point
            let add_convex_a = AddConvexRadius { object: a, radius: convex_radius_a };
            let add_convex_b = AddConvexRadius { object: b, radius: convex_radius_b };
            let transformed_a = TransformedConvexObject { transform: start, object: add_convex_a };
            match self.get_penetration_depth_step_epa(
                &transformed_a,
                &add_convex_b,
                penetration_tolerance,
                &mut hit.axis,
            ) {
                Some((point_a, point_b)) => (hit.point_a, hit.point_b) = (point_a, point_b),
                // Failed to get the deepest point, use points returned by GJK and use cast direction as normal
                None => hit.axis = direction,
            }
        } else if contact_normal_invalid {
            // If we weren't able to calculate a contact normal, use the cast direction instead
            hit.axis = direction;
        }

        Some(hit)
    }
}
