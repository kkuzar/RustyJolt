// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::*;
use rustyjolt_geometry::closest_point::*;
use rustyjolt_math::Vec3;

/// Tests the closest point from `point` to triangle (a, b, c).
fn check_closest_point_to_triangle(a: Vec3, b: Vec3, c: Vec3, point: Vec3, expected_point: Vec3, expected_set: u32) {
    // Make triangle relative to point so we can get the closest point to the origin
    let vertices = [a - point, b - point, c - point];

    // Test all permutations of ABC
    for order in [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]] {
        let [a, b, c] = order.map(|i| vertices[i]);
        let (closest, set) = get_closest_point_on_triangle::<false>(a, b, c);
        let expected = (0..3).map(|i| ((expected_set >> order[i]) & 1) << i).sum::<u32>();
        assert_eq!(set, expected);
        assert_approx!(point + closest, expected_point, 2.0e-5);
    }
}

// CPP: ClosestPointTests::TestLongTriangle
#[test]
fn long_triangle() {
    let a = Vec3::new(100.0, 1.0, 0.0);
    let b = Vec3::new(100.0, 1.0, 1.0);
    let c = Vec3::new(-100.0, 1.0, 0.0);
    let check = |point, expected, set| check_closest_point_to_triangle(a, b, c, point, expected, set);

    // Test interior
    check(Vec3::new(0.0, 0.0, 0.1), Vec3::new(0.0, 1.0, 0.1), 0b0111);

    // Edge AB
    check(Vec3::new(101.0, 0.0, 0.5), Vec3::new(100.0, 1.0, 0.5), 0b0011);

    // Edge AC
    check(Vec3::new(0.0, 0.0, -0.1), Vec3::new(0.0, 1.0, 0.0), 0b0101);

    // Edge BC
    let point_bc = Vec3::new(0.0, 0.0, 1.0);
    let bc = c - b;
    let closest_bc = b + ((point_bc - b).dot(bc) / bc.length_sq()) * bc;
    check(point_bc, closest_bc, 0b0110);

    // Vertex A
    check(Vec3::new(101.0, 0.0, -1.0), a, 0b0001);

    // Vertex B
    check(Vec3::new(101.0, 0.0, 2.0), b, 0b0010);

    // Vertex C
    check(Vec3::new(-101.0, 0.0, 0.0), c, 0b0100);
}

// CPP: ClosestPointTests::TestNearColinearTriangle
#[test]
fn near_colinear_triangle() {
    // A very long triangle that is nearly colinear
    let a = Vec3::new(99.9999847, 0.946687222, 99.9999847);
    let b = Vec3::new(-100.010002, 0.977360725, -100.010002);
    let c = Vec3::new(-100.000137, 0.977310658, -100.000137);

    // Closest point is on edge AC
    let ac = c - a;
    let expected_closest = a + (-a.dot(ac) / ac.length_sq()) * ac;

    check_closest_point_to_triangle(a, b, c, Vec3::zero(), expected_closest, 0b0101);
}

// CPP: ClosestPointTests::TestSmallTriangleWithPlaneGoingThroughOrigin
#[test]
fn small_triangle_with_plane_going_through_origin() {
    // A small but non-degenerate triangle whose plane almost goes through the origin
    let a = Vec3::new(-0.132395342, -0.294095188, -0.164812326);
    let b = Vec3::new(-0.126054004, -0.283950001, -0.159065604);
    let c = Vec3::new(-0.154956535, -0.284792334, -0.160523415);

    let (_, u, v, w) = get_bary_centric_coordinates_triangle(a, b, c);

    // Closest point should be close to origin
    assert_approx!(a * u + b * v + c * w, Vec3::zero());

    // Closest point should be outside triangle
    assert!(u < 0.0 || v > 0.0 || w < 0.0);
}
