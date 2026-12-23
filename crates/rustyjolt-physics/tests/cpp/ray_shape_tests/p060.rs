// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::test_ray_helper;
use rustyjolt_math::Vec3;
use rustyjolt_physics::*;

fn test(shape: &Shape, hit_a: [f32; 3], hit_b: [f32; 3]) {
    let [hit_a, hit_b] = [hit_a, hit_b].map(|[x, y, z]| Vec3::new(x, y, z));
    test_ray_helper(shape.clone(), hit_a, hit_b);
}

// CPP: RayShapeTests::TestCapsuleShapeRay
#[test]
fn capsule_shape_ray() {
    let shape = CapsuleShape::new(4.0, 2.0, None).unwrap().into();

    test(&shape, [-2.0, 0.0, 0.0], [2.0, 0.0, 0.0]);
    test(&shape, [0.0, -6.0, 0.0], [0.0, 6.0, 0.0]);
    test(&shape, [0.0, 0.0, -2.0], [0.0, 0.0, 2.0]);
}

// CPP: RayShapeTests::TestTaperedCapsuleShapeRay
#[test]
fn tapered_capsule_shape_ray() {
    let shape = TaperedCapsuleShapeSettings::new(3.0, 4.0, 2.0, None).create().unwrap();

    test(&shape, [0.0, 7.0, 0.0], [0.0, -5.0, 0.0]); // Top to bottom
    test(&shape, [-4.0, 3.0, 0.0], [4.0, 3.0, 0.0]); // Top sphere
    test(&shape, [0.0, 3.0, -4.0], [0.0, 3.0, 4.0]); // Top sphere
}

// CPP: RayShapeTests::TestCylinderShapeRay
#[test]
fn cylinder_shape_ray() {
    let shape = CylinderShape::new(4.0, 2.0, DEFAULT_CONVEX_RADIUS, None).unwrap().into();

    test(&shape, [-2.0, 0.0, 0.0], [2.0, 0.0, 0.0]);
    test(&shape, [0.0, -4.0, 0.0], [0.0, 4.0, 0.0]);
    test(&shape, [0.0, 0.0, -2.0], [0.0, 0.0, 2.0]);
}

// CPP: RayShapeTests::TestTaperedCylinderShapeRay
#[test]
fn tapered_cylinder_shape_ray() {
    let shape = TaperedCylinderShapeSettings::new(4.0, 1.0, 3.0, DEFAULT_CONVEX_RADIUS, None).create().unwrap();

    // Ray through origin
    test(&shape, [-2.0, 0.0, 0.0], [2.0, 0.0, 0.0]);
    test(&shape, [0.0, -4.0, 0.0], [0.0, 4.0, 0.0]);
    test(&shape, [0.0, 0.0, -2.0], [0.0, 0.0, 2.0]);

    // Ray halfway to the top
    test(&shape, [-1.5, 2.0, 0.0], [1.5, 2.0, 0.0]);
    test(&shape, [0.0, 2.0, -1.5], [0.0, 2.0, 1.5]);

    // Ray halfway to the bottom
    test(&shape, [-2.5, -2.0, 0.0], [2.5, -2.0, 0.0]);
    test(&shape, [0.0, -2.0, -2.5], [0.0, -2.0, 2.5]);
}
