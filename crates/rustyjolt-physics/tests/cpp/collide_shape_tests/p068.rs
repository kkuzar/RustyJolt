// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::{broad_phase_layers, layers};
use rustyjolt_math::{JPH_PI, Mat44, Quat, RMat44, RVec3, Vec3};
use rustyjolt_physics::*;

/// Compares a result for two spheres with their positions and radii.
fn compare_collide_shape_result_sphere(
    position1: Vec3,
    radius1: f32,
    position2: Vec3,
    radius2: f32,
    result: &CollideShapeResult,
) {
    // Test if the spheres overlap
    let delta = position2 - position1;
    let len = delta.length();
    assert!(len > 0.0);
    assert!(len <= radius1 + radius2);

    // Calculate the points on the surface and the vector that pushes 2 out of the collision
    let expected_point1 = position1 + delta * (radius1 / len);
    let expected_point2 = position2 - delta * (radius2 / len);
    let expected_penetration_axis = delta / len;

    assert_approx!(expected_point1, result.contact_point_on1);
    assert_approx!(expected_point2, result.contact_point_on2);
    assert_approx!(expected_penetration_axis, result.penetration_axis.normalized());
}

// CPP: CollideShapeTests::TestCollideShapeSphere
#[test]
fn collide_shape_sphere() {
    // Positions of the test sphere, and of the sphere in the physics system
    let (position1a, position1b) = (RVec3::new(10.0, 11.0, 12.0), RVec3::new(10.0, 21.0, 12.0));
    let (position2a, position2b) = (RVec3::new(13.0, 11.0, 12.0), RVec3::new(13.0, 22.0, 12.0));
    const RADIUS1: f32 = 2.0;
    const RADIUS2: f32 = 1.5;

    let shape1: Shape = SphereShape::new(RADIUS1, None).unwrap().into();
    let shape1_com = Mat44::translation(shape1.get_center_of_mass());
    let mut shape1_transform = RMat44::translation(position1a) * Mat44::rotation_x(0.1 * JPH_PI) * shape1_com;

    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let body2 = c.create_sphere(
        position2a,
        RADIUS2,
        EMotionType::Static,
        EMotionQuality::Discrete,
        layers::NON_MOVING,
        EActivation::DontActivate,
    );

    let moving =
        (SpecifiedBroadPhaseLayerFilter(broad_phase_layers::MOVING), SpecifiedObjectLayerFilter(layers::MOVING));
    let non_moving = (
        SpecifiedBroadPhaseLayerFilter(broad_phase_layers::NON_MOVING),
        SpecifiedObjectLayerFilter(layers::NON_MOVING),
    );

    let mut settings =
        CollideShapeSettings { back_face_mode: EBackFaceMode::CollideWithBackFaces, ..Default::default() };
    settings.base.active_edge_mode = EActiveEdgeMode::CollideWithAll;

    let collide = |transform, filters: &(SpecifiedBroadPhaseLayerFilter, SpecifiedObjectLayerFilter)| {
        let mut collector = AllHitCollisionCollector::default();
        c.system.get_narrow_phase_query().collide_shape(
            &shape1,
            Vec3::one(),
            transform,
            &settings,
            RVec3::zero(),
            &mut collector,
            &filters.0,
            &filters.1,
            &(),
            ShapeFilterArg::default(),
        );
        if collector.had_hit() {
            assert_eq!(collector.get_context().unwrap().body_id, body2);
        }
        collector.hits
    };
    let check = |hits: Vec<CollideShapeResult>, position1: RVec3, position2: RVec3| {
        assert!(!hits.is_empty());
        for hit in &hits {
            compare_collide_shape_result_sphere(position1.into(), RADIUS1, position2.into(), RADIUS2, hit);
        }
    };

    // Test against the wrong layer
    assert!(collide(shape1_transform, &moving).is_empty());

    // Test the collision at position A against the correct layer
    check(collide(shape1_transform, &non_moving), position1a, position2a);

    // Now move the body to position B
    let rotation = Quat::rotation(Vec3::axis_y(), 0.2 * JPH_PI);
    let bodies = c.system.get_body_interface();
    bodies.set_position_and_rotation(body2, position2b, rotation, EActivation::DontActivate);

    // Test that the original position does not collide any more
    assert!(collide(shape1_transform, &non_moving).is_empty());

    // Move the test shape to position B
    shape1_transform = RMat44::translation(position1b) * Mat44::rotation_z(0.3 * JPH_PI) * shape1_com;

    // Test against the wrong layer, then the collision
    assert!(collide(shape1_transform, &moving).is_empty());
    check(collide(shape1_transform, &non_moving), position1b, position2b);

    // Update the physics system (optimizes the broad phase), then test both again
    c.simulate(c.delta_time, || {});
    assert!(collide(shape1_transform, &moving).is_empty());
    check(collide(shape1_transform, &non_moving), position1b, position2b);
}
