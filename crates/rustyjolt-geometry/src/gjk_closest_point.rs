// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::closest_point::*;
use crate::{MinkowskiDifference, Support, TransformedConvexObject};
use rustyjolt_math::{Mat44, Vec3, square, std_max};

/// Distance, intersection and casts of convex objects.
///
/// Based on: A Fast and Robust GJK Implementation for Collision Detection of Convex Objects - Gino van den Bergen
#[derive(Clone, Debug, Default)]
pub struct GJKClosestPoint {
    /// Support points on A - B
    y: [Vec3; 4],
    /// Support points on A
    p: [Vec3; 4],
    /// Support points on B
    q: [Vec3; 4],
    /// Number of points in `y`, `p` and `q` that are valid
    num_points: usize,
    /// See [`GJKClosestPoint::set_continue_cast`].
    continue_cast: bool,
}

/// Limit for the steps of a cast, after which it assumes a hit. Most casts need less than 30 steps, but a long and thin
/// triangle can need more than 30,000.
///
/// C++ has no limit. With coordinates like 1.0e10 it can take millions of steps that each change lambda by the smallest
/// possible amount.
const MAX_CAST_STEPS: usize = 1_000_000;

/// The hit of a cast of object A against object B.
#[derive(Clone, Copy, Debug)]
pub struct CastShapeHit {
    /// The fraction along the sweep.
    pub lambda: f32,
    /// The contact point on A.
    pub point_a: Vec3,
    /// The contact point on B.
    pub point_b: Vec3,
    /// A vector from A to B, see the function that returns the hit. It is not normalized.
    pub axis: Vec3,
}

/// Moves the points that are in `set` to the front.
#[inline(always)]
fn update_point_set<const N: usize>(mut points: [&mut [Vec3; 4]; N], num_points: &mut usize, set: u32) {
    let mut count = 0;
    for i in 0..*num_points {
        if set & (1 << i) != 0 {
            for p in &mut points {
                p[count] = p[i];
            }
            count += 1;
        }
    }
    *num_points = count;
}

impl GJKClosestPoint {
    /// The point of the simplex `y` that is closest to the origin, its squared length and the set of points that form
    /// the new simplex (bit 0 = `y[0]`, bit 1 = `y[1]`, ...). `None` if the point is not closer than `prev_v_len_sq`.
    ///
    /// With `LAST_POINT_PART_OF_CLOSEST_FEATURE`, the last point is assumed to be part of the closest feature.
    #[inline(always)]
    fn get_closest<const LAST_POINT_PART_OF_CLOSEST_FEATURE: bool>(
        &self,
        prev_v_len_sq: f32,
    ) -> Option<(Vec3, f32, u32)> {
        let [y0, y1, y2, y3] = self.y;
        let (v, set) = match self.num_points {
            1 => (y0, 0b0001),
            2 => get_closest_point_on_line(y0, y1),
            3 => get_closest_point_on_triangle::<LAST_POINT_PART_OF_CLOSEST_FEATURE>(y0, y1, y2),
            _ => get_closest_point_on_tetrahedron::<LAST_POINT_PART_OF_CLOSEST_FEATURE>(y0, y1, y2, y3),
        };

        // Note, comparison order important: If v_len_sq is NaN then this expression will be false so we will return None
        let v_len_sq = v.length_sq();
        if v_len_sq < prev_v_len_sq { Some((v, v_len_sq, set)) } else { None }
    }

    /// The highest squared length of the points in `y`.
    #[inline(always)]
    fn get_max_y_length_sq(&self) -> f32 {
        self.y[1..self.num_points].iter().fold(self.y[0].length_sq(), |max, y| std_max(max, y.length_sq()))
    }

    /// The closest points on A and B, zero when there is no valid result.
    #[inline(always)]
    fn calculate_point_a_and_b(&self) -> (Vec3, Vec3) {
        let ([y0, y1, y2, _], [p0, p1, p2, _], [q0, q1, q2, _]) = (self.y, self.p, self.q);
        match self.num_points {
            1 => (p0, q0),
            2 => {
                let (_, u, v) = get_bary_centric_coordinates_line(y0, y1);
                (u * p0 + v * p1, u * q0 + v * q1)
            }
            3 => {
                let (_, u, v, w) = get_bary_centric_coordinates_triangle(y0, y1, y2);
                (u * p0 + v * p1 + w * p2, u * q0 + v * q1 + w * q2)
            }
            _ => (Vec3::zero(), Vec3::zero()),
        }
    }

    /// Tests if `a` and `b` intersect: if their distance is at most `tolerance`.
    ///
    /// `v` is the initial separating axis (zero if you don't know it yet). It becomes zero when the objects intersect,
    /// otherwise a separating axis in the direction from A to B with a meaningless length.
    pub fn intersects(&mut self, a: &impl Support, b: &impl Support, tolerance: f32, v: &mut Vec3) -> bool {
        let tolerance_sq = square(tolerance);

        // Reset state
        self.num_points = 0;

        // Previous length^2 of v
        let mut prev_v_len_sq = f32::MAX;

        // Each step makes the squared length smaller by more than the factor `f32::EPSILON`, and a length that is NaN or
        // infinite ends the loop. So there is an end, as in C++ without a limit: in theory after about 1.5e9 steps.
        loop {
            // Get support point of the minkowski sum A - B in the direction of v
            let w = a.get_support(*v) - b.get_support(-*v);

            // If the support point sA-B(v) is in the opposite direction as v, then we have found a separating axis and
            // there is no intersection
            if v.dot(w) < 0.0 {
                return false;
            }

            // Store the point for later use
            self.y[self.num_points] = w;
            self.num_points += 1;

            // Determine the new closest point
            let Some((closest, v_len_sq, set)) = self.get_closest::<true>(prev_v_len_sq) else {
                return false;
            };

            // It is a collision if there are 4 points (the origin is inside the tetrahedron), if v is very close to
            // zero or if v is very small compared to the length of y
            if set == 0xf || v_len_sq <= tolerance_sq || v_len_sq <= f32::EPSILON * self.get_max_y_length_sq() {
                *v = Vec3::zero();
                return true;
            }

            // The next separation axis to test is the negative of the closest point of the Minkowski sum to the origin
            // Note: This must be done before terminating as converged since the separating axis is -v
            *v = -closest;

            // If the squared length of v is not changing enough, we've converged and there is no collision
            if prev_v_len_sq - v_len_sq <= f32::EPSILON * prev_v_len_sq {
                return false;
            }
            prev_v_len_sq = v_len_sq;

            // Update the points of the simplex
            update_point_set([&mut self.y], &mut self.num_points, set);
        }
    }

    /// Returns the squared distance between `a` and `b` and the closest points on them.
    ///
    /// - The distance is 0 when it is less than `tolerance`. Then the points are invalid.
    /// - It is `f32::MAX` when the squared distance is more than `max_dist_sq`. Then the points are invalid.
    ///
    /// `v` is an initial guess for the separating axis, any vector that is not zero. It becomes zero when the distance
    /// is 0, otherwise the separating axis in the direction from A to B. The length of `v` is then the distance, or
    /// meaningless when the result is `f32::MAX`.
    pub fn get_closest_points(
        &mut self,
        a: &impl Support,
        b: &impl Support,
        tolerance: f32,
        max_dist_sq: f32,
        v: &mut Vec3,
    ) -> (f32, Vec3, Vec3) {
        let tolerance_sq = square(tolerance);

        // Reset state
        self.num_points = 0;

        // Length^2 of v
        let mut v_len_sq = v.length_sq();

        // Previous length^2 of v
        let mut prev_v_len_sq = f32::MAX;

        loop {
            // Get support points for shape A and B in the direction of v
            let p = a.get_support(*v);
            let q = b.get_support(-*v);

            // Get support point of the minkowski sum A - B of v
            let w = p - q;

            // Test if we have a separation of more than max_dist_sq, in which case we terminate early
            let dot = v.dot(w);
            if dot < 0.0 && dot * dot > v_len_sq * max_dist_sq {
                return (f32::MAX, Vec3::zero(), Vec3::zero());
            }

            // Store the point for later use
            self.y[self.num_points] = w;
            self.p[self.num_points] = p;
            self.q[self.num_points] = q;
            self.num_points += 1;

            let Some((closest, closest_len_sq, set)) = self.get_closest::<true>(prev_v_len_sq) else {
                self.num_points -= 1; // Undo add last point
                break;
            };
            v_len_sq = closest_len_sq;

            // If there are 4 points, the origin is inside the tetrahedron and we're done
            if set == 0xf {
                *v = Vec3::zero();
                v_len_sq = 0.0;
                break;
            }

            // Update the points of the simplex
            update_point_set([&mut self.y, &mut self.p, &mut self.q], &mut self.num_points, set);

            // If v is very close to zero or very small compared to the length of y, we consider this a collision
            if v_len_sq <= tolerance_sq || v_len_sq <= f32::EPSILON * self.get_max_y_length_sq() {
                *v = Vec3::zero();
                v_len_sq = 0.0;
                break;
            }

            // The next separation axis to test is the negative of the closest point of the Minkowski sum to the origin
            // Note: This must be done before terminating as converged since the separating axis is -v
            *v = -closest;

            // If the squared length of v is not changing enough, we've converged and there is no collision
            if prev_v_len_sq - v_len_sq <= f32::EPSILON * prev_v_len_sq {
                break;
            }
            prev_v_len_sq = v_len_sq;
        }

        debug_assert!(v.length_sq() == v_len_sq || v_len_sq.is_nan());

        // Get the closest points
        let (point_a, point_b) = self.calculate_point_a_and_b();
        (v_len_sq, point_a, point_b)
    }

    /// The simplex after [`GJKClosestPoint::get_closest_points`]: the points on A - B, on A and on B. It contains the
    /// origin if the returned squared distance was 0.
    pub fn get_closest_points_simplex(&self) -> (&[Vec3], &[Vec3], &[Vec3]) {
        let n = self.num_points;
        (&self.y[..n], &self.p[..n], &self.q[..n])
    }

    /// Returns the fraction lambda, from 0 up to `max_lambda`, where the ray `ray_origin + lambda * ray_direction`
    /// comes closer to `a` than `tolerance`.
    ///
    /// Code based upon: Ray Casting against General Convex Objects with Application to Continuous Collision Detection -
    /// Gino van den Bergen
    pub fn cast_ray(
        &mut self,
        ray_origin: Vec3,
        ray_direction: Vec3,
        tolerance: f32,
        a: &impl Support,
        max_lambda: f32,
    ) -> Option<f32> {
        let tolerance_sq = square(tolerance);

        // Reset state
        self.num_points = 0;

        let mut lambda = 0.0;
        let mut x = ray_origin;
        let mut v = x - a.get_support(Vec3::zero());
        let mut v_len_sq = f32::MAX;
        let mut allow_restart = false;

        for _ in 0..MAX_CAST_STEPS {
            // Get new support point
            let p = a.get_support(v);
            let w = x - p;

            let v_dot_w = v.dot(w);
            if v_dot_w > 0.0 {
                // If ray and normal are in the same direction, we've passed A and there's no collision
                // Instead of checking >= 0, check with epsilon as we don't want the division below to overflow to
                // infinity as it can cause a float exception
                let v_dot_r = v.dot(ray_direction);
                if v_dot_r >= -1.0e-18 {
                    return None;
                }

                // Update the lower bound for lambda
                let delta = v_dot_w / v_dot_r;
                let old_lambda = lambda;
                lambda -= delta;

                // If lambda didn't change, we cannot converge any further and we assume a hit
                if old_lambda == lambda {
                    break;
                }

                // If lambda is bigger or equal than max, we don't have a hit
                if lambda >= max_lambda {
                    return None;
                }

                // Update x to new closest point on the ray
                x = ray_origin + lambda * ray_direction;

                // We've shifted x, so reset v_len_sq so that it is not used as early out for get_closest
                v_len_sq = f32::MAX;

                // We allow rebuilding the simplex once after x changes because the simplex was built
                // for another x and numerical round off builds up as you keep adding points to an
                // existing simplex
                allow_restart = true;
            }

            // Add p to set P: P = P U {p}
            self.p[self.num_points] = p;
            self.num_points += 1;

            // Calculate Y = {x} - P
            for i in 0..self.num_points {
                self.y[i] = x - self.p[i];
            }

            // Determine the new closest point from Y to origin
            let Some((closest, closest_len_sq, set)) = self.get_closest::<false>(v_len_sq) else {
                // Only allow 1 restart, if we still can't get a closest point
                // we're so close that we return this as a hit
                if !allow_restart {
                    break;
                }

                // If we fail to converge, we start again with the last point as simplex
                allow_restart = false;
                self.p[0] = p;
                self.num_points = 1;
                v = x - p;
                v_len_sq = f32::MAX;
                continue;
            };
            (v, v_len_sq) = (closest, closest_len_sq);

            if set == 0xf {
                // We're inside the tetrahedron, we have a hit (verify that length of v is 0)
                debug_assert!(v_len_sq == 0.0);
                break;
            }

            // Update the points P to form the new simplex
            // Note: We're not updating Y as Y will shift with x so we have to calculate it every iteration
            update_point_set([&mut self.p], &mut self.num_points, set);

            // Check if x is close enough to A
            if v_len_sq <= tolerance_sq {
                break;
            }
        }

        Some(lambda)
    }

    /// Returns the fraction lambda, from 0 up to `max_lambda`, where object `a` comes closer to object `b` than
    /// `tolerance`. A starts at `start` and moves over `lambda * direction`.
    pub fn cast_shape(
        &mut self,
        start: Mat44,
        direction: Vec3,
        tolerance: f32,
        a: &impl Support,
        b: &impl Support,
        max_lambda: f32,
    ) -> Option<f32> {
        // Transform the shape to be cast to the starting position
        let transformed_a = TransformedConvexObject { transform: start, object: a };

        // Calculate the minkowski difference B - A
        // A is moving, so we need to add the back side of B to the front side of A
        let difference = MinkowskiDifference { object_a: b, object_b: transformed_a };

        // Do a raycast against the Minkowski difference
        self.cast_ray(Vec3::zero(), direction, tolerance, &difference, max_lambda)
    }

    /// If [`GJKClosestPoint::cast_shape_with_radius`] goes on when rounding stops it before the objects touch. C++ does
    /// not (the default): it can then give a hit that is too early, with a gap and a wrong axis.
    pub fn set_continue_cast(&mut self, continue_cast: bool) {
        self.continue_cast = continue_cast;
    }

    /// As [`GJKClosestPoint::cast_shape`], for objects that a convex radius makes larger on all sides.
    ///
    /// The axis of the hit points from A to B along the smallest distance of separation. Its length is the separation
    /// of A and B without their convex radius. If it is near zero, the direction may not be accurate as the bodies may
    /// overlap when lambda = 0, and the points may not be the deepest points.
    ///
    /// C++ calls it `CastShape` too.
    pub fn cast_shape_with_radius(
        &mut self,
        start: Mat44,
        direction: Vec3,
        tolerance: f32,
        a: &impl Support,
        b: &impl Support,
        convex_radius_a: f32,
        convex_radius_b: f32,
        max_lambda: f32,
    ) -> Option<CastShapeHit> {
        let mut tolerance_sq = square(tolerance);

        // Calculate how close A and B (without their convex radius) need to be to each other in order for us to consider
        // this a collision
        let sum_convex_radius = convex_radius_a + convex_radius_b;

        // Transform the shape to be cast to the starting position
        let transformed_a = TransformedConvexObject { transform: start, object: a };

        // Reset state
        self.num_points = 0;

        let mut lambda = 0.0;
        let mut x = Vec3::zero(); // Since A is already transformed we can start the cast from zero
        // See cast_ray: v = x - a.get_support(Vec3::zero()) where a is the Minkowski difference B - A (see cast_shape
        // above) and x is zero
        let mut v = -b.get_support(Vec3::zero()) + transformed_a.get_support(Vec3::zero());
        let mut v_len_sq = f32::MAX;
        let mut allow_restart = false;

        // Keeps track of separating axis of the previous iteration.
        // Initialized at zero as we don't know if our first v is actually a separating axis.
        let mut prev_v = Vec3::zero();

        for _ in 0..MAX_CAST_STEPS {
            // Calculate the minkowski difference B - A
            // A is moving, so we need to add the back side of B to the front side of A
            // Keep the support points on A and B separate so that in the end we can calculate a contact point
            let p = transformed_a.get_support(-v);
            let q = b.get_support(v);
            let w = x - (q - p);

            // Difference from article to this code:
            // We did not include the convex radius in p and q in order to be able to calculate a good separating axis at
            // the end of the algorithm. However when moving forward along direction we do need to take this into account
            // so that we keep A and B separated by the sum of their convex radii.
            // From p we have to subtract: convex_radius_a * v / |v|
            // To q we have to add: convex_radius_b * v / |v|
            // This means that to w we have to add: -(convex_radius_a + convex_radius_b) * v / |v|
            // So to v . w we have to add: v . (-(convex_radius_a + convex_radius_b) * v / |v|)
            // = -(convex_radius_a + convex_radius_b) * |v|
            let v_dot_w = v.dot(w) - sum_convex_radius * v.length();
            if v_dot_w > 0.0 {
                // If ray and normal are in the same direction, we've passed A and there's no collision
                // Instead of checking >= 0, check with epsilon as we don't want the division below to overflow to
                // infinity as it can cause a float exception
                let v_dot_r = v.dot(direction);
                if v_dot_r >= -1.0e-18 {
                    return None;
                }

                // Update the lower bound for lambda
                let delta = v_dot_w / v_dot_r;
                let old_lambda = lambda;
                lambda -= delta;

                // If lambda didn't change, we cannot converge any further and we assume a hit
                // Not in C++: x can be on the plane of a support point while v is still long, so this is no hit yet. With
                // `continue_cast` the point goes into the simplex, which gives a shorter v, or none and the cast ends.
                if old_lambda == lambda {
                    if !self.continue_cast {
                        break;
                    }
                } else {
                    // If lambda is bigger or equal than max, we don't have a hit
                    if lambda >= max_lambda {
                        return None;
                    }

                    // Update x to new closest point on the ray
                    x = lambda * direction;

                    // We've shifted x, so reset v_len_sq so that it is not used as early out when get_closest returns None
                    v_len_sq = f32::MAX;

                    // Now that we've moved, we know that A and B are not intersecting at lambda = 0, so we can update our
                    // tolerance to stop iterating as soon as A and B are convex_radius_a + convex_radius_b apart
                    tolerance_sq = square(tolerance + sum_convex_radius);

                    // We allow rebuilding the simplex once after x changes because the simplex was built
                    // for another x and numerical round off builds up as you keep adding points to an
                    // existing simplex
                    allow_restart = true;
                }
            }

            // Add p to set P, q to set Q: P = P U {p}, Q = Q U {q}
            self.p[self.num_points] = p;
            self.q[self.num_points] = q;
            self.num_points += 1;

            // Calculate Y = {x} - (Q - P)
            self.calculate_y(x);

            // Determine the new closest point from Y to origin
            let Some((closest, closest_len_sq, set)) = self.get_closest::<false>(v_len_sq) else {
                // Only allow 1 restart, if we still can't get a closest point
                // we're so close that we return this as a hit
                if !allow_restart {
                    // The last support point did not produce a closer simplex, remove it so that
                    // the contact points are calculated from the previous valid simplex.
                    self.num_points -= 1;
                    break;
                }

                // If we fail to converge, we start again with the last point as simplex
                allow_restart = false;
                self.p[0] = p;
                self.q[0] = q;
                self.num_points = 1;
                v = x - q; // As in C++, although y[0] is x - (q - p)
                v_len_sq = f32::MAX;
                continue;
            };
            (v, v_len_sq) = (closest, closest_len_sq);

            if set == 0xf {
                // We're inside the tetrahedron, we have a hit (verify that length of v is 0)
                debug_assert!(v_len_sq == 0.0);
                break;
            }

            // Update the points P and Q to form the new simplex
            // Note: We're not updating Y as Y will shift with x so we have to calculate it every iteration
            update_point_set([&mut self.p, &mut self.q], &mut self.num_points, set);

            // Check if A and B are touching according to our tolerance
            if v_len_sq <= tolerance_sq {
                break;
            }

            // Store our v to return as separating axis
            prev_v = v;
        }

        // Calculate Y = {x} - (Q - P) again so we can calculate the contact points
        self.calculate_y(x);

        // Calculate the offset we need to apply to A and B to correct for the convex radius
        let normalized_v = v.normalized_or(Vec3::zero());
        let radius_a = convex_radius_a * normalized_v;
        let radius_b = convex_radius_b * normalized_v;

        // Get the contact point
        // Note that A and B will coincide when lambda > 0. In this case we use only B as it is more accurate as it
        // contains less terms.
        let ([y0, y1, y2, _], [p0, p1, p2, _], [q0, q1, q2, _]) = (self.y, self.p, self.q);
        let (point_a, point_b) = match self.num_points {
            0 => (Vec3::zero(), Vec3::zero()), // Only if the input is not finite or overflows
            1 => (p0 - radius_a, q0 + radius_b),
            2 => {
                let (_, u, v) = get_bary_centric_coordinates_line(y0, y1);
                (u * p0 + v * p1 - radius_a, u * q0 + v * q1 + radius_b)
            }
            // With a full simplex, we can't properly determine a contact point! As contact point we take the closest
            // point of the previous iteration.
            _ => {
                let (_, u, v, w) = get_bary_centric_coordinates_triangle(y0, y1, y2);
                (u * p0 + v * p1 + w * p2 - radius_a, u * q0 + v * q1 + w * q2 + radius_b)
            }
        };

        Some(CastShapeHit {
            lambda,
            point_a: if lambda > 0.0 { point_b } else { point_a },
            point_b,
            // In case we have a convex radius we can just return v,
            // otherwise v will be very small and we resort to returning previous v as an approximation.
            axis: if sum_convex_radius > 0.0 { -v } else { -prev_v },
        })
    }

    /// `y = x - (q - p)`
    #[inline(always)]
    fn calculate_y(&mut self, x: Vec3) {
        for i in 0..self.num_points {
            self.y[i] = x - (self.q[i] - self.p[i]);
        }
    }
}

/// Run by `cargo kani --no-overflow-checks -Z stubbing -p rustyjolt-geometry`.
#[cfg(kani)]
mod proofs {
    use super::*;
    use crate::closest_point::proofs::{
        any_dot, any_equal_length_sq, any_line_coordinates, any_on_line, any_on_tetrahedron, any_on_triangle,
        any_triangle_coordinates, any_vec3,
    };
    use std::cell::Cell;

    /// Gives any point. The proof looks at the paths with at most `calls` calls.
    struct Any {
        calls: Cell<u32>,
    }

    impl Any {
        fn other(&self) -> Self {
            Self { calls: self.calls.clone() }
        }
    }

    impl Support for Any {
        fn get_support(&self, _: Vec3) -> Vec3 {
            kani::assume(self.calls.get() > 0);
            self.calls.set(self.calls.get() - 1);
            any_vec3()
        }
    }

    /// One step of `intersects` and `get_closest_points` from any simplex that a step can leave. It ends the loop, or
    /// leaves 1 to 3 points and a squared length that is a number and smaller. A NaN or infinite length ends the loop.
    ///
    /// For the two casts there is no such proof, only this argument: `get_closest::<false>` gives the same kinds of sets, so
    /// 1 to 3 points stay too, and a restart leaves 1. Their length can grow again when `x` moves or after a restart, so
    /// only `MAX_CAST_STEPS` ends them.
    #[kani::proof]
    #[kani::unwind(7)]
    #[kani::stub(get_closest_point_on_line, any_on_line)]
    #[kani::stub(get_closest_point_on_triangle, any_on_triangle)]
    #[kani::stub(get_closest_point_on_tetrahedron, any_on_tetrahedron)]
    #[kani::stub(Vec3::dot, any_dot)]
    #[kani::stub(Vec3::length_sq, any_equal_length_sq)]
    fn gjk_step() {
        let mut gjk = GJKClosestPoint::default();
        gjk.y = [any_vec3(), any_vec3(), any_vec3(), any_vec3()];
        gjk.num_points = kani::any_where(|n| (1..=4).contains(n)); // With the new point
        let before = gjk.num_points;
        let prev_v_len_sq: f32 = kani::any_where(|v: &f32| v.is_finite());
        let step = gjk.get_closest::<true>(prev_v_len_sq);
        if let Some((_, v_len_sq, set)) = step {
            assert!(v_len_sq.is_finite() && v_len_sq < prev_v_len_sq);
            if set != 0xf {
                update_point_set([&mut gjk.y], &mut gjk.num_points, set);
                assert!((1..=3).contains(&gjk.num_points) && gjk.num_points <= before);
                kani::cover!(before == 4 && gjk.num_points == 3);
            }
        }
        kani::cover!(step.is_none());
    }

    /// The first 5 steps of the whole function reach every number of points. That later steps are safe too is not proved
    /// here: it rests on `gjk_step`, and for the casts on the argument there.
    #[kani::proof]
    #[kani::unwind(7)]
    #[kani::stub(get_closest_point_on_line, any_on_line)]
    #[kani::stub(get_closest_point_on_triangle, any_on_triangle)]
    #[kani::stub(get_closest_point_on_tetrahedron, any_on_tetrahedron)]
    #[kani::stub(Vec3::dot, any_dot)]
    #[kani::stub(Vec3::length_sq, any_equal_length_sq)]
    fn gjk_intersects_first_steps() {
        let mut gjk = GJKClosestPoint::default();
        let a = Any { calls: Cell::new(5) };
        gjk.intersects(&a, &a.other(), kani::any(), &mut any_vec3());
        kani::cover!(a.calls.get() == 0 && gjk.num_points == 4);
    }

    #[kani::proof]
    #[kani::unwind(7)]
    #[kani::stub(get_closest_point_on_line, any_on_line)]
    #[kani::stub(get_closest_point_on_triangle, any_on_triangle)]
    #[kani::stub(get_closest_point_on_tetrahedron, any_on_tetrahedron)]
    #[kani::stub(get_bary_centric_coordinates_line, any_line_coordinates)]
    #[kani::stub(get_bary_centric_coordinates_triangle, any_triangle_coordinates)]
    #[kani::stub(Vec3::dot, any_dot)]
    #[kani::stub(Vec3::length_sq, any_equal_length_sq)]
    fn gjk_closest_points_first_steps() {
        let mut gjk = GJKClosestPoint::default();
        let a = Any { calls: Cell::new(5) };
        gjk.get_closest_points(&a, &a.other(), kani::any(), kani::any(), &mut any_vec3());
        assert!(gjk.get_closest_points_simplex().0.len() <= 4);
        kani::cover!(a.calls.get() == 0 && gjk.num_points == 4);
    }

    #[kani::proof]
    #[kani::unwind(7)]
    #[kani::stub(get_closest_point_on_line, any_on_line)]
    #[kani::stub(get_closest_point_on_triangle, any_on_triangle)]
    #[kani::stub(get_closest_point_on_tetrahedron, any_on_tetrahedron)]
    #[kani::stub(get_bary_centric_coordinates_line, any_line_coordinates)]
    #[kani::stub(get_bary_centric_coordinates_triangle, any_triangle_coordinates)]
    #[kani::stub(Vec3::dot, any_dot)]
    #[kani::stub(Vec3::length_sq, any_equal_length_sq)]
    fn gjk_cast_ray_first_steps() {
        let mut gjk = GJKClosestPoint::default();
        let a = Any { calls: Cell::new(6) };
        gjk.cast_ray(any_vec3(), any_vec3(), kani::any(), &a, kani::any());
        kani::cover!(a.calls.get() == 0 && gjk.num_points == 4);
    }

    fn any_length(_: Vec3) -> f32 {
        kani::any()
    }

    fn any_normalized(_: Vec3, _: Vec3) -> Vec3 {
        any_vec3()
    }

    /// `start` changes only the values of the points, and those are already any.
    #[kani::proof]
    #[kani::unwind(7)]
    #[kani::stub(get_closest_point_on_line, any_on_line)]
    #[kani::stub(get_closest_point_on_triangle, any_on_triangle)]
    #[kani::stub(get_closest_point_on_tetrahedron, any_on_tetrahedron)]
    #[kani::stub(get_bary_centric_coordinates_line, any_line_coordinates)]
    #[kani::stub(get_bary_centric_coordinates_triangle, any_triangle_coordinates)]
    #[kani::stub(Vec3::dot, any_dot)]
    #[kani::stub(Vec3::length_sq, any_equal_length_sq)]
    #[kani::stub(Vec3::length, any_length)]
    #[kani::stub(Vec3::normalized_or, any_normalized)]
    fn gjk_cast_shape_first_steps() {
        let mut gjk = GJKClosestPoint::default();
        let a = Any { calls: Cell::new(6) };
        let (start, tolerance, radius, max_lambda) = (Mat44::identity(), kani::any(), kani::any(), kani::any());
        gjk.cast_shape_with_radius(start, any_vec3(), tolerance, &a, &a.other(), radius, kani::any(), max_lambda);
        kani::cover!(a.calls.get() == 0 && gjk.num_points == 4);
    }
}
