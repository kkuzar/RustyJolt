// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::*;

/// Tests that a ray misses a shape.
fn test_ray_miss(shape: &Shape, origin: Vec3, direction: Vec3) {
    let ray = RayCast { origin: origin - shape.get_center_of_mass(), direction };
    assert!(!shape.cast_ray(&ray, SubShapeIDCreator::default(), &mut RayCastResult::default()));
}

// CPP: RayShapeTests::TestConvexHullShapeRay
#[test]
fn convex_hull_shape_ray() {
    // Create convex hull shape of a box (off center so the center of mass is not zero)
    let points = (0..8).map(|i| Vec3::new([-2.0, 3.0][i >> 2], [-4.0, 5.0][i >> 1 & 1], [-6.0, 7.0][i & 1])).collect();
    let shape = ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None).create().unwrap();

    test_ray_helper(shape.clone(), Vec3::new(-2.0, 0.0, 0.0), Vec3::new(3.0, 0.0, 0.0));
    test_ray_helper(shape.clone(), Vec3::new(0.0, -4.0, 0.0), Vec3::new(0.0, 5.0, 0.0));
    test_ray_helper(shape.clone(), Vec3::new(0.0, 0.0, -6.0), Vec3::new(0.0, 0.0, 7.0));

    test_ray_miss(&shape, Vec3::new(-3.0, -5.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
    test_ray_miss(&shape, Vec3::new(-3.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
    test_ray_miss(&shape, Vec3::new(-3.0, 6.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
}
