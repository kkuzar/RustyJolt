// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::check_ray;
use rustyjolt_geometry::{ray_capsule, ray_cylinder};
use rustyjolt_physics::*;

// CPP: GJKTests::TestGJKRayCapsuleShape
#[test]
fn gjk_ray_capsule_shape() {
    let shape = CapsuleShape::new(1.1, 0.6, None).unwrap();
    let (half_height, radius) = (shape.get_half_height_of_cylinder(), shape.get_radius());
    check_ray(&shape.into(), |origin, direction| ray_capsule(origin, direction, half_height, radius));
}

// CPP: GJKTests::TestGJKRayCylinderShape
#[test]
fn gjk_ray_cylinder_shape() {
    let shape = CylinderShape::new(1.5, 0.6, 0.0, None).unwrap();
    let (half_height, radius) = (shape.get_half_height(), shape.get_radius());
    check_ray(&shape.into(), |origin, direction| ray_cylinder(origin, direction, half_height, radius));
}
