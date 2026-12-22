// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

mod p061a;
mod p061b;
mod p068;
mod p069;

use crate::common::{Approx, assert_approx};
use rustyjolt_math::{Mat44, Vec3};
use rustyjolt_physics::*;

// CPP: CollideShapeTests::TestBoxVsSphereLargeSeparationDistance
#[test]
fn box_vs_sphere_large_separation_distance() {
    const RADIUS: f32 = 1.0;
    const HALF_EXTENT: f32 = 10.0;
    let sphere_shape = SphereShape::new(RADIUS, None).unwrap().into();
    let box_shape = BoxShape::new(Vec3::replicate(HALF_EXTENT), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    let distances = [0.0, 0.5, 1.0, 5.0, 10.0, 50.0, 100.0, 500.0, 1000.0, 5000.0, 10000.0];
    for x in distances {
        for max_separation_distance in distances {
            let collide_settings = CollideShapeSettings { max_separation_distance, ..Default::default() };
            let mut collector = ClosestHitCollisionCollector::default();
            CollisionDispatch::collide_shape_vs_shape(
                &box_shape,
                &sphere_shape,
                Vec3::one(),
                Vec3::one(),
                &Mat44::identity(),
                &Mat44::translation(Vec3::new(x, 0.0, 0.0)),
                SubShapeIDCreator::default(),
                SubShapeIDCreator::default(),
                &collide_settings,
                &mut collector,
                ShapeFilterArg::default(),
            );

            let expected_penetration = HALF_EXTENT - (x - RADIUS);
            match collector.hit {
                Some(hit) => assert_approx!(expected_penetration, hit.penetration_depth, 1.0e-3),
                None => assert!(expected_penetration < -max_separation_distance),
            }
        }
    }
}
