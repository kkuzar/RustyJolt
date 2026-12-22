// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::*;
use rustyjolt_geometry::Plane;
use rustyjolt_math::*;

// CPP: PlaneTests::TestPlaneSignedDistance
#[test]
fn test_plane_signed_distance() {
    let p = Plane::from_point_and_normal(Vec3::new(0.0, 2.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
    assert_eq!(p.signed_distance(Vec3::new(5.0, 7.0, 0.0)), 5.0);
    assert_eq!(p.signed_distance(Vec3::new(5.0, -3.0, 0.0)), -5.0);
}

// CPP: PlaneTests::TestPlaneGetTransformed
#[test]
fn test_plane_get_transformed() {
    let transform = Mat44::rotation_translation(
        Quat::rotation(Vec3::new(1.0, 2.0, 3.0).normalized(), 0.1 * JPH_PI),
        Vec3::new(5.0, -7.0, 9.0),
    );

    let point = Vec3::new(11.0, 13.0, 15.0);
    let normal = Vec3::new(-3.0, 5.0, -7.0).normalized();

    let p1 = Plane::from_point_and_normal(point, normal).get_transformed(transform);
    let p2 = Plane::from_point_and_normal(transform * point, transform.multiply_3x3(normal));

    assert_approx!(p1.get_normal(), p2.get_normal());
    assert_approx!(p1.get_constant(), p2.get_constant(), 2.0e-6);
}

// CPP: PlaneTests::TestPlaneIntersectPlanes
#[test]
fn test_plane_intersect_planes() {
    let p1 = Plane::from_point_and_normal(Vec3::new(0.0, 2.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
    let p2 = Plane::from_point_and_normal(Vec3::new(3.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
    let p3 = Plane::from_point_and_normal(Vec3::new(0.0, 0.0, 4.0), Vec3::new(0.0, 0.0, 1.0));
    assert_eq!(Plane::intersect_planes(&p1, &p2, &p3), Some(Vec3::new(3.0, 2.0, 4.0)));

    let p4 = Plane::from_point_and_normal(Vec3::new(0.0, 3.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
    assert_eq!(Plane::intersect_planes(&p1, &p2, &p4), None);
}
