// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The tests of `UnitTests/Geometry/GJKTests.cpp` that need shapes.

mod p060;

use crate::common::{Approx, assert_approx};
use rustyjolt_geometry::*;
use rustyjolt_math::{Vec3, std_max};
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;

/// Compares GJK with a function that casts a ray (origin, direction).
fn check_ray(shape: &Shape, compare: impl Fn(Vec3, Vec3) -> f32) {
    let mut buffer = SupportBuffer::default();
    let support = shape.get_support_function(ESupportMode::IncludeConvexRadius, &mut buffer, Vec3::one()).unwrap();
    let mut random = Random::new(12345);

    for _ in 0..1000 {
        let [from, to] = std::array::from_fn(|_| {
            Vec3::new(random.range(-2.0, 2.0), random.range(-2.0, 2.0), random.range(-2.0, 2.0))
        });
        let direction = to - from;

        // Use GJK to cast a ray
        let hit = GJKClosestPoint::default().cast_ray(from, direction, 1.0e-4, &support, 1.0 + f32::EPSILON);
        let fraction1 = hit.unwrap_or(f32::MAX);

        // Use the comparison function
        let mut fraction2 = compare(from, direction);

        // The comparison functions work with infinite rays, so a fraction > 1 means a miss
        if fraction2 > 1.0 {
            fraction2 = f32::MAX;
        }

        assert_approx!(fraction1, fraction2, 0.01);
    }
}

// CPP: GJKTests::TestGJKRaySphereShape
#[test]
fn gjk_ray_sphere_shape() {
    let shape = SphereShape::new(1.1, None).unwrap();
    let radius = shape.get_radius();
    check_ray(&shape.into(), |origin, direction| ray_sphere(origin, direction, Vec3::zero(), radius));
}

// CPP: GJKTests::TestGJKRayBoxShape
#[test]
fn gjk_ray_box_shape() {
    let shape = BoxShape::new(Vec3::new(0.9, 1.0, 1.1), 0.0, None).unwrap();
    let bounds = AABox::new(-shape.get_half_extent(), shape.get_half_extent());
    check_ray(&shape.into(), |origin, direction| {
        std_max(ray_aabox(origin, &RayInvDirection::new(direction), &bounds), 0.0)
    });
}
