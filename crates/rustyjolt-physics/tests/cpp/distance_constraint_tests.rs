// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `DistanceConstraintTests.cpp`.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::unnecessary_cast))] // `Real` to `f32`

use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::*;
use rustyjolt_physics::*;

/// The distance constraint is a spring.
// CPP: DistanceConstraintTests::TestDistanceSpring
#[test]
fn test_distance_spring() {
    const FREQUENCY: f32 = 2.0;
    const DAMPING: f32 = 0.1;
    let initial_position = RVec3::new(10.0, 0.0, 0.0);

    for mode in [ESpringMode::StiffnessAndDamping, ESpringMode::FrequencyAndDamping] {
        let context = PhysicsTestContext::new(1.0 / 60.0, 1);
        context.zero_gravity();
        let (dynamic, discrete, activate) = (EMotionType::Dynamic, EMotionQuality::Discrete, EActivation::Activate);
        let body = context.create_sphere(initial_position, 0.5, dynamic, discrete, layers::MOVING, activate);
        let m = {
            let mut lock = context.system.get_body_lock_interface().write(body).unwrap();
            let body = lock.body();
            body.as_step().set_linear_damping(0.0);
            1.0 / body.as_ref().get_inverse_mass()
        };

        // Stiffness and damping of the spring
        let omega = 2.0 * JPH_PI * FREQUENCY;
        let k = m * square(omega);
        let c = 2.0 * m * DAMPING * omega;

        let (frequency, damping) = if mode == ESpringMode::StiffnessAndDamping { (k, c) } else { (FREQUENCY, DAMPING) };
        let constraint = DistanceConstraintSettings {
            point2: initial_position,
            min_distance: 0.0,
            max_distance: 0.0,
            limits_spring_settings: SpringSettings::new(mode, frequency, damping),
            ..Default::default()
        };
        context.create_constraint(BodyID::INVALID, body, &constraint);

        let (mut x, mut v) = (initial_position.get_x(), 0.0);
        let dt = context.delta_time;
        for _ in 0..120 {
            // Page 32 of "Soft Constraints: Reinventing The Spring", Erin Catto, GDC 2011: an implicit Euler spring
            v = (v - dt * k / m * x as f32) / (1.0 + dt * c / m + square(dt) * k / m);
            x += Real::from(v * dt);

            context.simulate_single_step();

            let position = context.system.get_body_interface().get_position(body);
            assert!((x - position.get_x()).abs() <= 5.0e-6, "{x} is not close to {position:?}");
            assert_eq!(position.get_y(), 0.0);
            assert_eq!(position.get_z(), 0.0);
        }
    }
}
