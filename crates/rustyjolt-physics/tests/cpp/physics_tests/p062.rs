// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{JPH_PI, Mat44, Quat, RMat44, RVec3, Vec3};
use rustyjolt_physics::*;

/// `CHECK_APPROX_EQUAL` for matrices compares the columns with the squared tolerance.
fn is_close(a: RMat44, b: RMat44, tolerance: f32) -> bool {
    a.is_close(b, tolerance * tolerance)
}

// CPP: PhysicsTests::TestPhysicsPosition
#[test]
fn physics_position() {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);

    // Translate / rotate the box
    let box_pos = Vec3::new(1.0, 2.0, 3.0);
    let box_rotation = Quat::rotation(Vec3::axis_x(), 0.25 * JPH_PI);

    // Translate / rotate the body
    let body_pos = RVec3::new(4.0, 5.0, 6.0);
    let body_rotation = Quat::rotation(Vec3::axis_y(), 0.3 * JPH_PI);
    let body_transform = RMat44::rotation_translation(body_rotation, body_pos);
    let com_transform = body_transform * Mat44::translation(box_pos);

    // Create body
    let cube = Shape::from(BoxShape::new(Vec3::one(), DEFAULT_CONVEX_RADIUS, None).unwrap());
    let shape = RotatedTranslatedShapeSettings::new(box_pos, box_rotation, cube).create().unwrap();
    let settings = BodyCreationSettings::new(shape, body_pos, body_rotation, EMotionType::Static, layers::NON_MOVING);
    let body = c.system.get_body_interface().create_body_without_id(&settings).unwrap();
    let body = body.as_ref();

    // Check that the correct positions / rotations are reported
    assert_approx!(body.get_position(), body_pos);
    assert!(body.get_rotation().is_close(body_rotation, 1.0e-12));
    assert!(is_close(body.get_world_transform(), body_transform, 1.0e-6));
    assert_approx!(body.get_center_of_mass_position(), com_transform.get_translation());
    assert!(is_close(body.get_center_of_mass_transform(), com_transform, 1.0e-6));
    let inverse = com_transform.inversed_rotation_translation();
    assert!(is_close(body.get_inverse_center_of_mass_transform(), inverse, 1.0e-5));
}

// CPP: PhysicsTests::TestPhysicsConstraintUserData
#[test]
fn physics_constraint_user_data() {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);

    // Create a body
    let (position, rotation) = (RVec3::zero(), Quat::identity());
    let (motion_type, quality) = (EMotionType::Dynamic, EMotionQuality::Discrete);
    let body =
        c.create_box(position, rotation, motion_type, quality, layers::MOVING, Vec3::one(), EActivation::Activate);

    // Create constraint with user data
    let mut constraint_settings = PointConstraintSettings::default();
    constraint_settings.base.base.user_data = 0x1234567887654321;
    let lock = c.system.get_body_lock_interface().read(body).unwrap();
    let mut constraint = constraint_settings.create(lock.body(), Body::fixed_to_world());
    assert_eq!(constraint.base().user_data, 0x1234567887654321);

    // Change the user data
    constraint.base_mut().user_data = 0x5678123443218765;
    assert_eq!(constraint.base().user_data, 0x5678123443218765);

    // Convert back to constraint settings
    let constraint_settings2 = constraint.get_constraint_settings().unwrap();
    assert_eq!(constraint_settings2.base().user_data, 0x5678123443218765);
}
