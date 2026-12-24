// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Finds the point of a line segment, triangle or tetrahedron that is closest to the origin.
//!
//! The functions that return a set describe the closest feature with one bit per vertex: 1 = a, 2 = b, 4 = c, 8 = d,
//! 5 = edge ac, 7 = interior of triangle abc and so on.

use rustyjolt_math::{Vec3, Vec4, clamp, difference_of_products, square};

/// The barycentric coordinates `(u, v)` of the point closest to the origin on the infinite line through `a` and `b`:
/// `a * u + b * v`. The first result is false when the points do not form a line; then the closest of them is used.
#[inline]
pub fn get_bary_centric_coordinates_line(a: Vec3, b: Vec3) -> (bool, f32, f32) {
    let ab = b - a;
    let denominator = ab.length_sq();
    if denominator < square(f32::EPSILON) {
        // Degenerate line segment, fallback to points
        if a.length_sq() < b.length_sq() { (false, 1.0, 0.0) } else { (false, 0.0, 1.0) }
    } else {
        let v = -a.dot(ab) / denominator;
        (true, 1.0 - v, v)
    }
}

/// The barycentric coordinates `(u, v, w)` of the point closest to the origin on the plane through `a`, `b` and `c`:
/// `a * u + b * v + c * w`. The first result is false when the points do not form a plane; then the longest edge is
/// used.
#[inline(always)]
pub fn get_bary_centric_coordinates_triangle(a: Vec3, b: Vec3, c: Vec3) -> (bool, f32, f32, f32) {
    // Taken from: Real-Time Collision Detection - Christer Ericson (Section: Barycentric Coordinates)
    // With p = 0
    // Adjusted to always include the shortest edge of the triangle in the calculation to improve numerical accuracy

    // First calculate the three edges
    let v0 = b - a;
    let v1 = c - a;
    let v2 = c - b;

    // Make sure that the shortest edge is included in the calculation to keep the products a * b - c * d as small as
    // possible to preserve accuracy
    let d00 = v0.length_sq();
    let d11 = v1.length_sq();
    let d22 = v2.length_sq();
    if d00 <= d22 {
        // Use v0 and v1 to calculate barycentric coordinates
        let d01 = v0.dot(v1);

        // Denominator must be positive:
        // |v0|^2 * |v1|^2 - (v0 . v1)^2 = |v0|^2 * |v1|^2 * (1 - cos(angle)^2) >= 0
        let denominator = difference_of_products(d00, d11, d01, d01);
        // (1 - cos(angle)^2) == 1.0e-6 or angle ~ 0.06 degrees which means the triangle is degenerate and we fall
        // back to calculating the closest point on the longest edge
        if denominator <= 1.0e-6 * d00 * d11 {
            if d00 > d11 {
                let (_, u, v) = get_bary_centric_coordinates_line(a, b);
                (false, u, v, 0.0)
            } else {
                let (_, u, w) = get_bary_centric_coordinates_line(a, c);
                (false, u, 0.0, w)
            }
        } else {
            let a0 = a.dot(v0);
            let a1 = a.dot(v1);
            let v = difference_of_products(d01, a1, d11, a0) / denominator;
            let w = difference_of_products(d01, a0, d00, a1) / denominator;
            (true, 1.0 - v - w, v, w)
        }
    } else {
        // Use v1 and v2 to calculate barycentric coordinates
        let d12 = v1.dot(v2);

        let denominator = difference_of_products(d11, d22, d12, d12);
        if denominator <= 1.0e-6 * d11 * d22 {
            // Degenerate triangle, return coordinates along longest edge
            if d11 > d22 {
                let (_, u, w) = get_bary_centric_coordinates_line(a, c);
                (false, u, 0.0, w)
            } else {
                let (_, v, w) = get_bary_centric_coordinates_line(b, c);
                (false, 0.0, v, w)
            }
        } else {
            let c1 = c.dot(v1);
            let c2 = c.dot(v2);
            let u = difference_of_products(d22, c1, d12, c2) / denominator;
            let v = difference_of_products(d11, c2, d12, c1) / denominator;
            (true, u, v, 1.0 - u - v)
        }
    }
}

/// The point of the line segment `a`, `b` that is closest to the origin, and the set of its feature.
#[inline]
pub fn get_closest_point_on_line(a: Vec3, b: Vec3) -> (Vec3, u32) {
    let (_, u, v) = get_bary_centric_coordinates_line(a, b);
    if v <= 0.0 {
        (a, 0b0001)
    } else if u <= 0.0 {
        (b, 0b0010)
    } else {
        (u * a + v * b, 0b0011)
    }
}

/// The point of the triangle `a`, `b`, `c` that is closest to the origin, and the set of its feature.
///
/// With `MUST_INCLUDE_C`, the function assumes that C is part of the closest feature and does less work. If this is
/// not true, it returns a closest point on the other features.
#[inline(always)]
pub fn get_closest_point_on_triangle<const MUST_INCLUDE_C: bool>(in_a: Vec3, b: Vec3, in_c: Vec3) -> (Vec3, u32) {
    // Taken from: Real-Time Collision Detection - Christer Ericson (Section: Closest Point on Triangle to Point)
    // With p = 0

    // The most accurate normal is calculated by using the two shortest edges
    // See: https://box2d.org/posts/2014/01/troublesome-triangle/
    // The difference in normals is most pronounced when one edge is much smaller than the others (in which case the
    // other 2 must have roughly the same length). Therefore we can suffice by just picking the shortest from 2 edges
    // and use that with the 3rd edge to calculate the normal.
    // In this case we ensure that ab is shorter than bc by swapping a and c if it is not.
    let swap_ac = (in_c - b).length_sq() < (in_a - b).length_sq();
    let (a, c) = if swap_ac { (in_c, in_a) } else { (in_a, in_c) };

    // Calculate normal
    let ab = b - a;
    let ac = c - a;
    let n = ab.cross_precise(ac);
    let n_len_sq = n.length_sq();

    // Check degenerate. square(f32::EPSILON) was too small and caused numerical problems, see test case
    // TestCollideParallelTriangleVsCapsule
    if n_len_sq < 1.0e-10 {
        // Degenerate, fallback to vertices and edges

        // Start with vertex C being the closest
        let mut closest = (in_c, 0b0100);
        let mut best_dist_sq = in_c.length_sq();
        let mut test = |q: Vec3, set| {
            let dist_sq = q.length_sq();
            if dist_sq < best_dist_sq {
                closest = (q, set);
                best_dist_sq = dist_sq;
            }
        };

        // If the closest point must include C then A or B cannot be closest
        // Note that we test vertices first because we want to prefer a closest vertex over a closest edge (this
        // results in a set with fewer bits set)
        if !MUST_INCLUDE_C {
            test(in_a, 0b0001);
            test(b, 0b0010);
        }

        let mut test_edge = |start: Vec3, edge: Vec3, set| {
            let len_sq = edge.length_sq();
            if len_sq > square(f32::EPSILON) {
                let v = clamp(-start.dot(edge) / len_sq, 0.0, 1.0);
                test(start + v * edge, set);
            }
        };
        test_edge(a, ac, 0b0101);
        test_edge(b, in_c - b, 0b0110);

        // If the closest point must include C then AB cannot be closest
        if !MUST_INCLUDE_C {
            test_edge(in_a, b - in_a, 0b0011);
        }

        return closest;
    }

    // Check if P in vertex region outside A
    let ap = -a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, if swap_ac { 0b0100 } else { 0b0001 }); // barycentric coordinates (1,0,0)
    }

    // Check if P in vertex region outside B
    let bp = -b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (b, 0b0010); // barycentric coordinates (0,1,0)
    }

    // Check if P in edge region of AB, if so return projection of P onto AB
    if d1 * d4 <= d3 * d2 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (a + v * ab, if swap_ac { 0b0110 } else { 0b0011 }); // barycentric coordinates (1-v,v,0)
    }

    // Check if P in vertex region outside C
    let cp = -c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (c, if swap_ac { 0b0001 } else { 0b0100 }); // barycentric coordinates (0,0,1)
    }

    // Check if P in edge region of AC, if so return projection of P onto AC
    if d5 * d2 <= d1 * d6 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (a + w * ac, 0b0101); // barycentric coordinates (1-w,0,w)
    }

    // Check if P in edge region of BC, if so return projection of P onto BC
    let d4_d3 = d4 - d3;
    let d5_d6 = d5 - d6;
    if d3 * d6 <= d5 * d4 && d4_d3 >= 0.0 && d5_d6 >= 0.0 {
        let w = d4_d3 / (d4_d3 + d5_d6);
        return (b + w * (c - b), if swap_ac { 0b0011 } else { 0b0110 }); // barycentric coordinates (0,1-w,w)
    }

    // P inside face region.
    // Here we deviate from Christer Ericson's article to improve accuracy.
    // Determine distance between triangle and origin: distance = (centroid - origin) . normal / |normal|
    // Closest point to origin is then: distance . normal / |normal|
    // Note that this way of calculating the closest point is much more accurate than first calculating barycentric
    // coordinates and then calculating the closest point based on those coordinates.
    (n * (a + b + c).dot(n) / (3.0 * n_len_sq), 0b0111)
}

/// Tests for the planes abc, acd, adb and bdc of a tetrahedron if the origin is outside of them, with a small
/// tolerance.
#[inline(always)]
fn origin_outside_of_tetrahedron_planes(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> [bool; 4] {
    let ab = b - a;
    let ac = c - a;
    let ad = d - a;
    let bd = d - b;
    let bc = c - b;

    let ab_cross_ac = ab.cross_precise(ac);
    let ac_cross_ad = ac.cross_precise(ad);
    let ad_cross_ab = ad.cross_precise(ab);
    let bd_cross_bc = bd.cross_precise(bc);

    // For each plane get the side on which the origin is
    let signp = [a.dot(ab_cross_ac), a.dot(ac_cross_ad), a.dot(ad_cross_ab), b.dot(bd_cross_bc)];

    // For each plane get the side that is outside (determined by the 4th point)
    let signd =
        Vec4::new(ad.dot(ab_cross_ac), ab.dot(ac_cross_ad), ac.dot(ad_cross_ab), -ab.dot(bd_cross_bc)).get_sign_bits();

    // The winding of all triangles has been chosen so that signd should have the
    // same sign for all components. If this is not the case the tetrahedron
    // is degenerate and we return that the origin is in front of all sides
    match signd {
        0 => signp.map(|s| s >= -f32::EPSILON),
        0xf => signp.map(|s| s <= f32::EPSILON),
        _ => [true; 4],
    }
}

/// The point of the tetrahedron `a`, `b`, `c`, `d` that is closest to the origin, and the set of its feature: all
/// 4 bits when the origin is in the interior.
///
/// With `MUST_INCLUDE_D`, the function assumes that D is part of the closest feature and does less work. If this is
/// not true, it returns a closest point on the other features.
#[inline(always)]
pub fn get_closest_point_on_tetrahedron<const MUST_INCLUDE_D: bool>(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> (Vec3, u32) {
    // Taken from: Real-Time Collision Detection - Christer Ericson (Section: Closest Point on Tetrahedron to Point)
    // With p = 0

    // Start out assuming point inside all halfspaces, so closest to itself
    let mut closest = (Vec3::zero(), 0b1111);
    let mut best_dist_sq = f32::MAX;

    // Determine for each of the faces of the tetrahedron if the origin is in front of the plane
    let [outside_abc, outside_acd, outside_adb, outside_bdc] = origin_outside_of_tetrahedron_planes(a, b, c, d);

    if outside_abc {
        // If the closest point must include D then ABC cannot be closest but the closest point
        // cannot be an interior point either so we return A as closest point
        closest = if MUST_INCLUDE_D { (a, 0b0001) } else { get_closest_point_on_triangle::<false>(a, b, c) };
        best_dist_sq = closest.0.length_sq();
    }

    if outside_acd {
        let (q, set) = get_closest_point_on_triangle::<MUST_INCLUDE_D>(a, c, d);
        let dist_sq = q.length_sq();
        if dist_sq < best_dist_sq {
            best_dist_sq = dist_sq;
            closest = (q, (set & 0b0001) + ((set & 0b0110) << 1));
        }
    }

    // For the next two faces: keep original vertex order, it doesn't matter if the triangle is facing inward or outward
    // and it improves consistency for GJK which will always add a new vertex D and keep the closest
    // feature from the previous iteration in ABC
    if outside_adb {
        let (q, set) = get_closest_point_on_triangle::<MUST_INCLUDE_D>(a, b, d);
        let dist_sq = q.length_sq();
        if dist_sq < best_dist_sq {
            best_dist_sq = dist_sq;
            closest = (q, (set & 0b0011) + ((set & 0b0100) << 1));
        }
    }

    if outside_bdc {
        let (q, set) = get_closest_point_on_triangle::<MUST_INCLUDE_D>(b, c, d);
        if q.length_sq() < best_dist_sq {
            closest = (q, set << 1);
        }
    }

    closest
}

/// Run by `cargo kani --no-overflow-checks -Z stubbing -p rustyjolt-geometry`.
#[cfg(kani)]
pub(crate) mod proofs {
    use super::*;

    pub fn any_vec3() -> Vec3 {
        Vec3::new(kani::any(), kani::any(), kani::any())
    }

    /// For `Vec3::dot`: any number is more than what the function can give.
    pub fn any_dot(_: Vec3, _: Vec3) -> f32 {
        kani::any()
    }

    fn any_length_sq(_: Vec3) -> f32 {
        kani::any()
    }

    fn any_cross(_: Vec3, _: Vec3) -> Vec3 {
        any_vec3()
    }

    /// For `Vec3::length_sq` of a vector that is itself any: 0 for zero, the same for `-v`, and else any length or NaN.
    pub fn any_equal_length_sq(v: Vec3) -> f32 {
        v[0].abs()
    }

    pub fn any_line_coordinates(_: Vec3, _: Vec3) -> (bool, f32, f32) {
        (kani::any(), kani::any(), kani::any())
    }

    pub fn any_triangle_coordinates(_: Vec3, _: Vec3, _: Vec3) -> (bool, f32, f32, f32) {
        (kani::any(), kani::any(), kani::any(), kani::any())
    }

    // What the proofs below show of the functions. The proofs of GJK use these in place of them.

    pub fn any_on_line(_: Vec3, _: Vec3) -> (Vec3, u32) {
        (any_vec3(), kani::any_where(|set| (1..=0b0011).contains(set)))
    }

    pub fn any_on_triangle<const MUST_INCLUDE_C: bool>(_: Vec3, _: Vec3, _: Vec3) -> (Vec3, u32) {
        (any_vec3(), kani::any_where(|set| (1..=0b0111).contains(set)))
    }

    pub fn any_on_tetrahedron<const MUST_INCLUDE_D: bool>(_: Vec3, _: Vec3, _: Vec3, _: Vec3) -> (Vec3, u32) {
        let set = kani::any_where(|set| (1..=0b1111).contains(set));
        (if set == 0b1111 { Vec3::zero() } else { any_vec3() }, set)
    }

    /// For any input, also NaN, the set is not empty and has only points that exist.
    #[kani::proof]
    #[kani::stub(Vec3::dot, any_dot)]
    #[kani::stub(Vec3::length_sq, any_length_sq)]
    #[kani::stub(Vec3::cross_precise, any_cross)]
    fn closest_point_sets_of_line_and_triangle() {
        let (_, line) = get_closest_point_on_line(any_vec3(), any_vec3());
        assert!((1..=0b0011).contains(&line));
        let (_, set) = get_closest_point_on_triangle::<false>(any_vec3(), any_vec3(), any_vec3());
        assert!((1..=0b0111).contains(&set));
        let (_, set_with_c) = get_closest_point_on_triangle::<true>(any_vec3(), any_vec3(), any_vec3());
        assert!((1..=0b0111).contains(&set_with_c));
        kani::cover!(line == 3 && set == 7 && set_with_c == 6);
    }

    /// The same for the tetrahedron. The set has all points only when the closest point is the origin.
    #[kani::proof]
    #[kani::stub(Vec3::dot, any_dot)]
    #[kani::stub(Vec3::length_sq, any_length_sq)]
    #[kani::stub(Vec3::cross_precise, any_cross)]
    #[kani::stub(get_closest_point_on_triangle, any_on_triangle)]
    fn closest_point_sets_of_tetrahedron() {
        let (a, b, c, d) = (any_vec3(), any_vec3(), any_vec3(), any_vec3());
        let (v, set) = if kani::any() {
            get_closest_point_on_tetrahedron::<false>(a, b, c, d)
        } else {
            get_closest_point_on_tetrahedron::<true>(a, b, c, d)
        };
        assert!((1..=0b1111).contains(&set));
        assert!(set != 0b1111 || (0..3).all(|i| v[i] == 0.0));
        kani::cover!(set == 0b1111);
        kani::cover!(set == 0b1110);
    }
}
