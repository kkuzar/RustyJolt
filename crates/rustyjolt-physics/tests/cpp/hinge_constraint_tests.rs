// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `HingeConstraintTests.cpp`.

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{JPH_PI, Mat44, Quat, RVec3, Vec3, degrees_to_radians, square};
use rustyjolt_physics::*;

// CPP: HingeConstraintTests::TestHingeSpring
#[test]
fn test_hinge_spring() {
    const INITIAL_ANGLE: f32 = degrees_to_radians(100.0);
    const FREQUENCY: f32 = 2.0;
    const DAMPING: f32 = 0.1;

    for mode in [ESpringMode::StiffnessAndDamping, ESpringMode::FrequencyAndDamping] {
        let context = PhysicsTestContext::new(1.0 / 60.0, 1);
        let (dynamic, discrete, activate) = (EMotionType::Dynamic, EMotionQuality::Discrete, EActivation::Activate);
        let body = context.create_sphere(RVec3::zero(), 0.5, dynamic, discrete, layers::MOVING, activate);
        let inertia = {
            let mut lock = context.system.get_body_lock_interface().write(body).unwrap();
            let body = lock.body();
            body.as_step().set_angular_damping(0.0);
            body.as_step().set_allow_sleeping(false);
            let inverse_inertia = body.as_ref().get_inverse_inertia_for_rotation(Mat44::identity());
            inverse_inertia.inversed_3x3().get_axis_y().length()
        };

        // Stiffness and damping of the spring
        let omega = 2.0 * JPH_PI * FREQUENCY;
        let k = inertia * square(omega);
        let c = 2.0 * inertia * DAMPING * omega;

        let (frequency, damping) = if mode == ESpringMode::StiffnessAndDamping { (k, c) } else { (FREQUENCY, DAMPING) };
        let constraint = HingeConstraintSettings {
            limits_min: 0.0,
            limits_max: 0.0,
            limits_spring_settings: SpringSettings::new(mode, frequency, damping),
            ..Default::default()
        };
        context.create_constraint(BodyID::INVALID, body, &constraint);

        let bodies = context.system.get_body_interface();
        bodies.set_rotation(body, Quat::rotation(Vec3::axis_y(), INITIAL_ANGLE), activate);

        let (mut angle, mut angular_v) = (INITIAL_ANGLE, 0.0);
        let dt = context.delta_time;
        for _ in 0..120 {
            // Page 32 of "Soft Constraints: Reinventing The Spring", Erin Catto, GDC 2011: an implicit Euler spring
            angular_v = (angular_v - dt * k / inertia * angle) / (1.0 + dt * c / inertia + square(dt) * k / inertia);
            angle += angular_v * dt;

            context.simulate_single_step();

            let (actual_axis, mut actual_angle) = bodies.get_rotation(body).get_axis_angle();
            if actual_axis.get_y() < 0.0 {
                actual_angle = -actual_angle;
            }
            assert_approx!(angle, actual_angle, degrees_to_radians(0.1));
            assert_approx!(actual_axis.get_x(), 0.0);
            assert_approx!(actual_axis.get_z(), 0.0);
        }
    }
}
