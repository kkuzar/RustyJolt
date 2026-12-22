// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `f32` to `Real`

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{Quat, RMat44, RVec3, Vec3, cos, degrees_to_radians};
use rustyjolt_physics::*;

fn cast(c: &PhysicsTestContext, cast: &RShapeCast, settings: &ShapeCastSettings, collector: &mut CastShapeCollector) {
    let query = c.system.get_narrow_phase_query();
    query.cast_shape(cast, settings, RVec3::zero(), collector, &(), &(), &(), ShapeFilterArg::default());
}

// CPP: CastShapeTests::TestCastShapePenetrationDepthOrdering
#[test]
fn cast_shape_penetration_depth_ordering() {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);

    // Create 10 boxes that are 0.2 thick in the X axis and 4 in Y and Z, next to each other from X = 0 to X = 2
    let bodies: Vec<_> = (0..10)
        .map(|i| {
            c.create_body_with_shape(
                BoxShape::new(Vec3::new(0.1, 2.0, 2.0), DEFAULT_CONVEX_RADIUS, None).unwrap(),
                RVec3::new((0.1 + 0.2 * i as f32).into(), 0.0, 0.0),
                Quat::identity(),
                EMotionType::Static,
                EMotionQuality::Discrete,
                layers::NON_MOVING,
                EActivation::DontActivate,
            )
        })
        .collect();

    let mut settings = ShapeCastSettings { return_deepest_point: true, ..Default::default() };
    settings.set_back_face_mode(EBackFaceMode::CollideWithBackFaces);
    settings.base.collision_tolerance = 1.0e-5; // Increased precision
    settings.base.penetration_tolerance = 1.0e-5;
    let sphere = SphereShape::new(1.0, None).unwrap().into();
    let shape_cast = |x, direction| {
        let start = RMat44::translation(RVec3::new(x, 0.0, 0.0));
        RShapeCast::new(&sphere, Vec3::one(), start, Vec3::new(direction, 0.0, 0.0))
    };
    let x_axis = Vec3::new(1.0, 0.0, 0.0);
    let cos_1 = cos(degrees_to_radians(1.0));

    {
        // From -5 to 5: hits the first body
        let mut collector = ClosestHitCollisionCollector::default();
        cast(&c, &shape_cast(-5.0, 10.0), &settings, &mut collector);
        let hit = collector.hit.unwrap();
        assert_eq!(hit.base.body_id2, bodies[0]);
        assert_approx!(hit.fraction, 4.0 / 10.0);
        assert!(hit.base.penetration_axis.normalized().dot(x_axis) > cos_1);
        assert_approx!(hit.base.penetration_depth, 0.0);
        assert_approx!(hit.base.contact_point_on1, Vec3::zero(), 2.0e-3);
        assert_approx!(hit.base.contact_point_on2, Vec3::zero(), 2.0e-3);
        assert!(!hit.is_back_face_hit);
    }

    {
        // From 5 to -5: hits the last body
        let mut collector = ClosestHitCollisionCollector::default();
        cast(&c, &shape_cast(5.0, -10.0), &settings, &mut collector);
        let hit = collector.hit.unwrap();
        assert_eq!(hit.base.body_id2, bodies[9]);
        assert_approx!(hit.fraction, 2.0 / 10.0, 1.0e-4);
        assert!(hit.base.penetration_axis.normalized().dot(-x_axis) > cos_1);
        assert_approx!(hit.base.penetration_depth, 0.0);
        assert_approx!(hit.base.contact_point_on1, 2.0 * x_axis, 4.0e-4);
        assert_approx!(hit.base.contact_point_on2, 2.0 * x_axis, 4.0e-4);
        assert!(!hit.is_back_face_hit);
    }

    {
        // From 1.05 to 11: intersects with all bodies, and is deepest in bodies[5]
        let mut collector = AllHitCollisionCollector::default();
        cast(&c, &shape_cast(1.05, 10.0), &settings, &mut collector);
        collector.sort();
        assert_eq!(collector.hits.len(), 10);
        let hit = &collector.hits[0];
        assert_eq!(hit.base.body_id2, bodies[5]);
        assert_approx!(hit.fraction, 0.0);
        assert!(hit.base.penetration_axis.normalized().dot(x_axis) > cos_1);
        assert_approx!(hit.base.penetration_depth, 1.05);
        // The box starts at 1.0, the center of the sphere adds 0.05, and its radius is 1
        assert_approx!(hit.base.contact_point_on1, 2.05 * x_axis, 2.0e-5);
        assert_approx!(hit.base.contact_point_on2, x_axis, 2.0e-5);
        assert!(!hit.is_back_face_hit);
    }
}

// CPP: CastShapeTests::TestCastShapeInitiallyIntersecting
#[test]
fn cast_shape_initially_intersecting() {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    c.create_box(
        RVec3::zero(),
        Quat::identity(),
        EMotionType::Static,
        EMotionQuality::Discrete,
        layers::NON_MOVING,
        Vec3::new(1.5, 0.5, 1.5),
        EActivation::DontActivate,
    );

    let box_shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    let start = RMat44::rotation_translation(Quat::identity(), RVec3::new(0.01, 0.95, 0.0));
    let shape_cast = RShapeCast::new(&box_shape, Vec3::one(), start, Vec3::new(0.0, -0.5, 0.0));
    let mut collector = ClosestHitCollisionCollector::default();
    cast(&c, &shape_cast, &ShapeCastSettings::default(), &mut collector);

    let hit = collector.hit.unwrap();
    assert_eq!(hit.fraction, 0.0);
    assert!(!hit.is_back_face_hit);
}
