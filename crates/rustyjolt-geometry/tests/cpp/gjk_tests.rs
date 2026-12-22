// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::*;
use rustyjolt_geometry::*;
use rustyjolt_math::*;
use rustyjolt_testkit::Random;

// CPP: GJKTests::TestGJKIntersectSphere
#[test]
fn gjk_intersect_sphere() {
    let mut gjk = GJKClosestPoint::default();

    // Sphere 1 is centered around the origin
    let s1 = Sphere::new(Vec3::zero(), 1.0);

    // Shere 2 is far away from s1
    let c2 = Vec3::new(10.0, 10.0, 10.0);
    let s2 = Sphere::new(c2, 1.0);

    // Sphere 3 is exactly 2 away from s1
    let c3 = Vec3::replicate(2.0 / 3.0_f32.sqrt());
    let s3 = Sphere::new(c3, 1.0);

    // Test sphere s1 and s2, they should not collide
    assert!(!gjk.intersects(&s1, &s2, 1.0e-4, &mut Vec3::zero()));

    // Test sphere s1 and s3, they should touch exactly
    assert!(gjk.intersects(&s1, &s3, 1.0e-4, &mut Vec3::zero()));

    // Test sphere s1 and s2, they should not collide, verify their closest points
    let (d_sq, pa, pb) = gjk.get_closest_points(&s1, &s2, 1.0e-4, LARGE_FLOAT, &mut Vec3::zero());
    assert_approx!(c2.length() - 2.0, d_sq.sqrt(), 1.0e-4);
    assert_approx!(c2.normalized(), pa, 1.0e-4);
    assert_approx!(c2 - c2.normalized(), pb, 1.0e-4);

    // Test sphere s1 and s3, they should touch exactly, verify their closest points
    let (d_sq, pa, pb) = gjk.get_closest_points(&s1, &s3, 1.0e-4, LARGE_FLOAT, &mut Vec3::zero());
    assert_approx!(0.0, d_sq.sqrt(), 1.0e-4);
    assert_approx!(c2.normalized(), pa, 1.0e-4);
    assert_approx!(c2.normalized(), pb, 1.0e-4);
}

fn check_intersect<A: Support, B: Support>(
    create_a: fn(&mut Random) -> A,
    create_b: fn(&mut Random) -> B,
    compare: fn(&A, &B, bool, f32) -> bool,
) {
    let mut random = Random::new(12345);

    const COUNT: u32 = 10000;

    let mut hits = 0;

    let mut gjk = GJKClosestPoint::default();

    for _ in 0..COUNT {
        let shape1 = create_a(&mut random);
        let shape2 = create_b(&mut random);

        // Use GJK to test for intersection
        const TOLERANCE: f32 = 1.0e-4;
        let result_gjk = gjk.intersects(&shape1, &shape2, TOLERANCE, &mut Vec3::zero());

        // Compare with reference function and increase tolerance a bit to account for floating point imprecision
        assert!(compare(&shape1, &shape2, result_gjk, 2.0 * TOLERANCE));

        hits += u32::from(result_gjk);
    }

    // Check that there were enough hits so that the test is representative
    let hit_rate = 100.0 * hits as f32 / COUNT as f32;
    assert!(hit_rate > 30.0);
    assert!(hit_rate < 70.0);
}

fn random_vec3(random: &mut Random) -> Vec3 {
    Vec3::new(random.range(-2.0, 2.0), random.range(-2.0, 2.0), random.range(-2.0, 2.0))
}

fn create_sphere(random: &mut Random) -> Sphere {
    Sphere::new(random_vec3(random), random.range(0.5, 2.0))
}

// CPP: GJKTests::TestGJKSphereVsSphereIntersect
#[test]
fn gjk_sphere_vs_sphere_intersect() {
    check_intersect(create_sphere, create_sphere, |a, b, is_intersecting, tolerance| {
        // Test without and with tolerance if the results are equal
        a.overlaps(b) == is_intersecting
            || Sphere::new(a.get_center(), a.get_radius() + tolerance).overlaps(b) == is_intersecting
    });
}

// CPP: GJKTests::TestGJKSphereVsBoxIntersect
#[test]
fn gjk_sphere_vs_box_intersect() {
    let create_box = |random: &mut Random| AABox::from_two_points(random_vec3(random), random_vec3(random));
    check_intersect(create_sphere, create_box, |a, b, is_intersecting, tolerance| {
        // Test without and with tolerance if the results are equal
        a.overlaps_box(b) == is_intersecting
            || Sphere::new(a.get_center(), a.get_radius() + tolerance).overlaps_box(b) == is_intersecting
    });
}

fn check_ray<A: Support>(a: &A, compare: fn(&A, Vec3, Vec3) -> f32) {
    let mut random = Random::new(12345);

    for _ in 0..1000 {
        let from = random_vec3(&mut random);
        let to = random_vec3(&mut random);
        let direction = to - from;

        // Use GJK to cast a ray
        let hit = GJKClosestPoint::default().cast_ray(from, direction, 1.0e-4, a, 1.0 + f32::EPSILON);
        let fraction1 = hit.unwrap_or(f32::MAX);

        // Use the comparison function
        let mut fraction2 = compare(a, from, direction);

        // The comparison functions work with infinite rays, so a fraction > 1 means a miss
        if fraction2 > 1.0 {
            fraction2 = f32::MAX;
        }

        assert_approx!(fraction1, fraction2, 0.01);
    }
}

// CPP: GJKTests::TestGJKRaySphere
#[test]
fn gjk_ray_sphere() {
    let sphere = Sphere::new(Vec3::new(0.1, 0.2, 0.3), 1.1);
    check_ray(&sphere, |sphere, origin, direction| {
        ray_sphere(origin, direction, sphere.get_center(), sphere.get_radius())
    });
}

// CPP: GJKTests::TestGJKRayBox
#[test]
fn gjk_ray_box() {
    let bounds = AABox::new(Vec3::new(-0.9, -1.0, -1.1), Vec3::new(0.8, 0.9, 1.0));
    check_ray(&bounds, |bounds, origin, direction| {
        std_max(ray_aabox(origin, &RayInvDirection::new(direction), bounds), 0.0)
    });
}

// CPP: GJKTests::TestGJKRayTriangle
#[test]
fn gjk_ray_triangle() {
    let triangle =
        TriangleConvexSupport([Vec3::new(0.1, 0.9, 0.3), Vec3::new(-0.9, -0.5, 0.2), Vec3::new(0.7, -0.3, -0.1)]);
    check_ray(&triangle, |&TriangleConvexSupport([v1, v2, v3]), origin, direction| {
        ray_triangle(origin, direction, v1, v2, v3)
    });
}
