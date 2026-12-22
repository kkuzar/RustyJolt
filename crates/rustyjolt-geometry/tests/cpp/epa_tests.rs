// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::*;
use rustyjolt_geometry::*;
use rustyjolt_math::*;
use rustyjolt_testkit::Random;

/// The angle between two vectors in degrees.
fn angle_between_vectors(v1: Vec3, v2: Vec3) -> f32 {
    let dot = v1.dot(v2);
    let len = v1.length() * v2.length();
    radians_to_degrees(acos(dot / len))
}

/// Tests box versus sphere and compares the analytical solution with that of the EPA algorithm.
/// Returns if a collision was detected.
fn collide_box_sphere(matrix: Mat44, aabox: AABox, sphere: Sphere) -> bool {
    let transformed_box = TransformedConvexObject { transform: matrix, object: aabox };
    let transformed_sphere = TransformedConvexObject { transform: matrix, object: sphere };

    // Use EPA algorithm. Don't use convex radius to avoid EPA being skipped because the inner hulls are not touching.
    let mut v1 = Vec3::axis_x();
    let hit = EPAPenetrationDepth::default().get_penetration_depth(
        &transformed_box,
        &transformed_box,
        0.0,
        &transformed_sphere,
        &transformed_sphere,
        0.0,
        1.0e-2,
        f32::EPSILON,
        &mut v1,
    );

    // Analytical solution
    let pa2 = aabox.get_closest_point(sphere.get_center());
    let v2 = sphere.get_center() - pa2;
    let intersect2 = v2.length_sq() <= square(sphere.get_radius());

    assert_eq!(hit.is_some(), intersect2);
    if let Some((pa1, pb1)) = hit {
        // Analytical solution of contact on B
        let pb2 = sphere.get_center() - sphere.get_radius() * v2.normalized_or(Vec3::zero());

        // Transform analytical solution
        let v2 = matrix.multiply_3x3(v2);
        let pa2 = matrix * pa2;
        let pb2 = matrix * pb2;

        // Check angle between v1 and v2
        assert!(angle_between_vectors(v1, v2) < 0.1);

        // Check delta between contact on A
        assert!((pa2 - pa1).length() < 9.0e-4);

        // Check delta between contact on B
        assert!((pb2 - pb1).length() < 9.0e-4);
    }
    hit.is_some()
}

/// Tests multiple boxes against spheres and transforms both with `matrix`.
fn collide_boxes_with_spheres(matrix: Mat44) {
    let v = Vec3::new;
    let check = |min, max, center, radius, expected| {
        assert_eq!(collide_box_sphere(matrix, AABox::new(min, max), Sphere::new(center, radius)), expected);
    };

    // Sphere just missing face of box
    check(v(-2.0, -3.0, -4.0), v(2.0, 3.0, 4.0), v(4.0, 0.0, 0.0), 1.99, false);

    // Sphere just touching face of box
    check(v(-2.0, -3.0, -4.0), v(2.0, 3.0, 4.0), v(4.0, 0.0, 0.0), 2.01, true);

    // Sphere deeply penetrating box on face
    check(v(-2.0, -3.0, -4.0), v(2.0, 3.0, 4.0), v(3.0, 0.0, 0.0), 2.0, true);

    // Sphere just missing box on edge
    check(v(1.0, 1.0, -2.0), v(2.0, 2.0, 2.0), v(4.0, 4.0, 0.0), 8.0_f32.sqrt() - 0.01, false);

    // Sphere just penetrating box on edge
    check(v(1.0, 1.0, -2.0), v(2.0, 2.0, 2.0), v(4.0, 4.0, 0.0), 8.0_f32.sqrt() + 0.01, true);

    // Sphere just missing box on vertex
    check(v(1.0, 1.0, 1.0), v(2.0, 2.0, 2.0), v(4.0, 4.0, 4.0), 12.0_f32.sqrt() - 0.01, false);

    // Sphere just penetrating box on vertex
    check(v(1.0, 1.0, 1.0), v(2.0, 2.0, 2.0), v(4.0, 4.0, 4.0), 12.0_f32.sqrt() + 0.01, true);
}

// CPP: EPATests::TestEPASphereBox
#[test]
fn epa_sphere_box() {
    // Test identity transform
    collide_boxes_with_spheres(Mat44::identity());

    // Test some random rotations/translations
    let mut random = Random::default();
    for _ in 0..10 {
        let rotation = Quat::random(|| random.bits());
        let translation = Vec3::random(|| random.bits());
        collide_boxes_with_spheres(Mat44::rotation_translation(rotation, translation));
    }
}

/// Collides two spheres without a convex radius. Returns the penetration axis and the points.
fn collide_spheres(a: Sphere, b: Sphere) -> (Vec3, Vec3, Vec3) {
    let mut v = Vec3::axis_x();
    let (pa, pb) = EPAPenetrationDepth::default()
        .get_penetration_depth(&a, &a, 0.0, &b, &b, 0.0, 1.0e-4, f32::EPSILON, &mut v)
        .expect("the spheres collide");
    (v, pa, pb)
}

// CPP: EPATests::TestEPASphereSphereOverlapping
#[test]
fn epa_sphere_sphere_overlapping() {
    // Worst case: Two spheres exactly overlapping
    // In this case the Minkowski sum is a sphere which means the EPA algorithm will be building a convex hull of a full
    // sphere and run out of triangles resulting in a pretty bad approximation
    let sphere = Sphere::new(Vec3::new(1.0, 2.0, 3.0), 2.0);
    let (v, pa, pb) = collide_spheres(sphere, sphere);
    let delta_a = (pa - sphere.get_center()).length() - sphere.get_radius();
    assert!(delta_a.abs() < 0.07);
    let delta_b = (pb - sphere.get_center()).length() - sphere.get_radius();
    assert!(delta_b.abs() < 0.07);
    let delta_penetration = (pa - pb).length() - 2.0 * sphere.get_radius();
    assert!(delta_penetration.abs() < 0.14);
    let angle = angle_between_vectors(v, pa - pb);
    assert!(angle < 0.02);
}

// CPP: EPATests::TestEPASphereSphereNearOverlapping
#[test]
fn epa_sphere_sphere_near_overlapping() {
    // Near worst case: Two spheres almost exactly overlapping
    // Still limited by amount of triangles in the hull but more precise
    let sphere1 = Sphere::new(Vec3::new(1.0, 2.0, 3.0), 2.0);
    let sphere2 = Sphere::new(Vec3::new(1.1, 2.0, 3.0), 1.8);
    let (v, pa, pb) = collide_spheres(sphere1, sphere2);
    let delta_a = (pa - sphere1.get_center()).length() - sphere1.get_radius();
    assert!(delta_a.abs() < 0.05);
    let delta_b = (pb - sphere2.get_center()).length() - sphere2.get_radius();
    assert!(delta_b.abs() < 0.05);
    let delta_penetration = (pa - pb).length()
        - (sphere1.get_radius() + sphere2.get_radius() - (sphere1.get_center() - sphere2.get_center()).length());
    assert!(delta_penetration.abs() < 0.06);
    let angle = angle_between_vectors(v, pa - pb);
    assert!(angle < 0.02);
}

/// Casts a sphere with radius 1 from `start` against the same sphere in the origin.
fn cast_sphere(start: Vec3, direction: Vec3) -> Option<CastShapeHit> {
    let sphere = Sphere::new(Vec3::zero(), 1.0);
    let max_lambda = 1.0 + f32::EPSILON;
    EPAPenetrationDepth::default().cast_shape(
        Mat44::translation(start),
        direction,
        1.0e-4,
        1.0e-4,
        &sphere,
        &sphere,
        0.0,
        0.0,
        true,
        max_lambda,
    )
}

// CPP: EPATests::TestEPACastSphereSphereMiss
#[test]
fn epa_cast_sphere_sphere_miss() {
    // C++ also checks that the output parameters did not change
    assert!(cast_sphere(Vec3::new(-10.0, 2.1, 0.0), Vec3::new(20.0, 0.0, 0.0)).is_none());
}

// CPP: EPATests::TestEPACastSphereSphereInitialOverlap
#[test]
fn epa_cast_sphere_sphere_initial_overlap() {
    let hit = cast_sphere(Vec3::new(-1.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 0.0)).expect("the spheres overlap");
    assert_eq!(hit.lambda, 0.0);
    assert_approx!(hit.point_a, Vec3::zero(), 5.0e-3);
    assert_approx!(hit.point_b, Vec3::new(-1.0, 0.0, 0.0), 5.0e-3);
    assert_approx!(hit.axis.normalized_or(Vec3::zero()), Vec3::new(1.0, 0.0, 0.0), 1.0e-2);
}

// CPP: EPATests::TestEPACastSphereSphereHit
#[test]
fn epa_cast_sphere_sphere_hit() {
    let hit = cast_sphere(Vec3::new(-10.0, 0.0, 0.0), Vec3::new(20.0, 0.0, 0.0)).expect("the sphere hits");
    assert_approx!(hit.lambda, 8.0 / 20.0);
    assert_approx!(hit.point_a, Vec3::new(-1.0, 0.0, 0.0));
    assert_approx!(hit.point_b, Vec3::new(-1.0, 0.0, 0.0));
    assert_approx!(hit.axis.normalized_or(Vec3::zero()), Vec3::new(1.0, 0.0, 0.0));
}
