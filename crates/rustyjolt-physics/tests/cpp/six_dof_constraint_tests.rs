// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `SixDOFConstraintTests.cpp`.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::unnecessary_cast))] // `Real` to `f32`

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::*;
use rustyjolt_physics::*;

/// The constraint is a spring for each combination of the translation axes.
// CPP: SixDOFConstraintTests::TestSixDOFSpring
#[test]
fn test_six_dof_spring() {
    const FREQUENCY: f32 = 2.0;
    const DAMPING: f32 = 0.1;

    for spring_axis in 0b001..=0b111_i16 {
        for mode in [ESpringMode::StiffnessAndDamping, ESpringMode::FrequencyAndDamping] {
            let [x, y, z] = [(10.0, 1), (8.0, 2), (6.0, 4)].map(|(scale, bit)| scale * Real::from(spring_axis & bit));
            let initial_position = RVec3::new(x, y, z);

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

            let (frequency, damping) =
                if mode == ESpringMode::StiffnessAndDamping { (k, c) } else { (FREQUENCY, DAMPING) };
            let mut constraint = SixDOFConstraintSettings { position2: initial_position, ..Default::default() };
            let axes: Vec<usize> = (0..3).filter(|axis| (1 << axis) & spring_axis != 0).collect();
            for &axis in &axes {
                constraint.limits_spring_settings[axis] = SpringSettings::new(mode, frequency, damping);
                constraint.set_limited_axis(EAxis::ALL[axis], 0.0, 0.0);
            }
            context.create_constraint(BodyID::INVALID, body, &constraint);

            let (mut x, mut v) = (initial_position, Vec3::zero());
            let dt = context.delta_time;
            for _ in 0..120 {
                // Page 32 of "Soft Constraints: Reinventing The Spring", Erin Catto, GDC 2011: an implicit Euler spring
                for &axis in &axes {
                    let velocity = (v[axis] - dt * k / m * x[axis] as f32) / (1.0 + dt * c / m + square(dt) * k / m);
                    v.set_component(axis, velocity);
                }
                x += v * dt;

                context.simulate_single_step();

                assert_approx!(x, context.system.get_body_interface().get_position(body), 1.0e-5);
            }
        }
    }
}

/// A velocity motor whose spring has only damping accelerates with `-damping * velocity error`, for each mass and inertia.
// CPP: SixDOFConstraintTests::TestSixDOFMotorVelocityAcceleration
#[test]
fn test_six_dof_motor_velocity_acceleration() {
    const DAMPING: f32 = 4.0;
    const TARGET_VELOCITY: f32 = 5.0;

    for axis in EAxis::ALL {
        let i = axis as usize;
        let is_rotation = i >= 3;
        for radius in [0.5, 1.0] {
            let context = PhysicsTestContext::new(1.0 / 60.0, 1);
            context.zero_gravity();
            let (dynamic, discrete, activate) = (EMotionType::Dynamic, EMotionQuality::Discrete, EActivation::Activate);
            let body = context.create_sphere(RVec3::zero(), radius, dynamic, discrete, layers::MOVING, activate);

            let mut settings = SixDOFConstraintSettings::default();
            settings.motor_settings[i].spring_settings =
                SpringSettings::new(ESpringMode::MassNormalizedStiffnessAndDamping, 0.0, DAMPING);
            let id = context.create_constraint(BodyID::INVALID, body, &settings);
            let mut target = Vec3::zero();
            target.set_component(i % 3, TARGET_VELOCITY);
            let changed = context.system.with_constraint_as(id, |constraint: &mut SixDOFConstraint| {
                constraint.set_motor_state(axis, EMotorState::PositionAndVelocity);
                if is_rotation {
                    constraint.set_target_angular_velocity_cs(target);
                } else {
                    constraint.set_target_velocity_cs(target);
                }
            });
            assert!(changed.is_some());

            // The same implicit Euler spring as above without stiffness
            let mut v = 0.0;
            let dt = context.delta_time;
            for _ in 0..120 {
                v = (v + dt * DAMPING * TARGET_VELOCITY) / (1.0 + dt * DAMPING);
                context.simulate_single_step();
                let mut expected = Vec3::zero();
                expected.set_component(i % 3, v);
                let bodies = context.system.get_body_interface();
                let actual =
                    if is_rotation { bodies.get_angular_velocity(body) } else { bodies.get_linear_velocity(body) };
                assert_approx!(expected, actual, 1.0e-5);
            }
        }
    }
}

/// All axes are fixed, and the body itself cannot rotate around X and Y.
// CPP: SixDOFConstraintTests::TestSixDOFLockedRotation
#[test]
fn test_six_dof_locked_rotation() {
    let context = PhysicsTestContext::new(1.0 / 60.0, 1);
    let bodies = context.system.get_body_interface();
    let shape: Shape = BoxShape::new(Vec3::replicate(1.0), DEFAULT_CONVEX_RADIUS, None).unwrap().into();

    let (static_, layer) = (EMotionType::Static, layers::NON_MOVING);
    let settings1 = BodyCreationSettings::new(shape.clone(), RVec3::zero(), Quat::identity(), static_, layer);
    let body1 = context.create_body(&settings1, EActivation::Activate);

    let (position2, rotation2) = (RVec3::new(3.0, 0.0, 0.0), Quat::identity());
    let mut settings2 = BodyCreationSettings::new(shape, position2, rotation2, EMotionType::Dynamic, layers::MOVING);
    settings2.allowed_dofs = EAllowedDOFs::ROTATION_Z
        | EAllowedDOFs::TRANSLATION_X
        | EAllowedDOFs::TRANSLATION_Y
        | EAllowedDOFs::TRANSLATION_Z;
    let body2 = context.create_body(&settings2, EActivation::Activate);

    let mut six_dof = SixDOFConstraintSettings::default();
    EAxis::ALL.into_iter().for_each(|axis| six_dof.make_fixed_axis(axis));
    context.create_constraint(body1, body2, &six_dof);

    context.simulate(1.0, || {});

    assert_approx!(bodies.get_position(body2), position2, 5.0e-3);
    let rotation = bodies.get_rotation(body2);
    assert!(rotation.is_close(rotation2, 2.5e-5) || rotation.is_close(-rotation2, 2.5e-5), "{rotation:?}");
}
