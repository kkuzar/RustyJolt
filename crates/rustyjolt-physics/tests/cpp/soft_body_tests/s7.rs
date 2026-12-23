// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::soft_body::{SoftBodyCreationSettings, SoftBodySharedSettings};
use std::sync::Arc;

// CPP: SoftBodyTests::TestCustomUpdate
#[test]
fn custom_update() {
    let c = PhysicsTestContext::default();
    let bi = c.system.get_body_interface();

    let cube = Arc::new(SoftBodySharedSettings::create_cube(4, 0.25).unwrap());
    let mut sb_settings = SoftBodyCreationSettings::new(cube, RVec3::zero(), Quat::identity(), layers::MOVING);
    sb_settings.linear_damping = 0.0;
    let body = bi.create_soft_body(&sb_settings).unwrap();
    c.read(body, |body| assert!(!body.is_in_broad_phase()));

    // Update the body manually for 1 second
    const NUM_STEPS: u32 = 60;
    for _ in 0..NUM_STEPS {
        c.system.custom_update_soft_body(body, c.delta_time).unwrap();
    }

    // The body should have fallen
    let total_time = NUM_STEPS as f32 * c.delta_time;
    let gravity = c.system.get_gravity();
    let expected_position = c.predict_position(RVec3::zero(), Vec3::zero(), gravity, total_time);
    #[cfg_attr(not(feature = "double-precision"), expect(clippy::unnecessary_cast))]
    let length = expected_position.length() as f32;
    assert_approx!(bi.get_position(body), expected_position, 0.05 * length);
    assert_approx!(bi.get_linear_velocity(body), gravity * total_time, 0.05 * 9.81 * total_time);

    bi.destroy_body(body);
}
