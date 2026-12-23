// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `SliderConstraintTests.cpp`.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion, clippy::unnecessary_cast))] // `Real`

use crate::common::{Approx, assert_approx};
use crate::contact_listener_tests::logging_contact_listener::LoggingContactListener;
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use EActivation::{Activate, DontActivate};
use EMotionType::{Dynamic, Kinematic, Static};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3, cubed, square};
use rustyjolt_physics::*;
use std::sync::Arc;

/// `PhysicsTestContext c;`
fn context() -> PhysicsTestContext {
    PhysicsTestContext::new(1.0 / 60.0, 1)
}

fn create_box(c: &PhysicsTestContext, position: RVec3, motion_type: EMotionType, activation: EActivation) -> BodyID {
    let layer = if motion_type == Static { layers::NON_MOVING } else { layers::MOVING };
    c.create_box(position, Quat::identity(), motion_type, EMotionQuality::Discrete, layer, Vec3::one(), activation)
}

/// A slider in the direction X in the middle of the bodies.
fn slider() -> SliderConstraintSettings {
    let mut settings = SliderConstraintSettings { auto_detect_point: true, ..Default::default() };
    settings.set_slider_axis(Vec3::axis_x());
    settings
}

const INITIAL_POS: RVec3 = RVec3::new(3.0, 0.0, 0.0);

/// Two boxes next to each other, the second is dynamic.
fn two_boxes(c: &PhysicsTestContext, motion_type1: EMotionType) -> [BodyID; 2] {
    [create_box(c, RVec3::zero(), motion_type1, Activate), create_box(c, INITIAL_POS, Dynamic, Activate)]
}

/// A step away from the start in the direction of the slider.
fn along_x(distance: f32) -> RVec3 {
    RVec3::new(distance.into(), 0.0, 0.0)
}

fn check(c: &PhysicsTestContext, body: BodyID, velocity: Vec3, position: RVec3) {
    let bodies = c.system.get_body_interface();
    assert_approx!(velocity, bodies.get_linear_velocity(body), 1.0e-4);
    assert_approx!(position, bodies.get_position(body), 1.0e-4);
}

// CPP: SliderConstraintTests::TestSliderConstraintLimitMin
#[test]
fn test_slider_constraint_limit_min() {
    const LIMIT_MIN: f32 = -7.0;

    let c = context();
    let [body1, body2] = two_boxes(&c, Static);
    let bodies = c.system.get_body_interface();

    // So fast that it arrives well before 1 second
    bodies.set_linear_velocity(body2, -Vec3::new(10.0, 0.0, 0.0));

    // The bodies go through each other
    let group_filter = Arc::new(GroupFilterTable::new(0));
    for body in [body1, body2] {
        bodies.set_collision_group(
            body,
            CollisionGroup { group_filter: Some(group_filter.clone()), group_id: 0, sub_group_id: 0 },
        );
    }

    let settings = SliderConstraintSettings { limits_min: LIMIT_MIN, limits_max: 0.0, ..slider() };
    c.create_constraint(body1, body2, &settings);
    c.simulate(1.0, || {});
    check(&c, body2, Vec3::zero(), INITIAL_POS + along_x(LIMIT_MIN));
}

// CPP: SliderConstraintTests::TestSliderConstraintLimitMax
#[test]
fn test_slider_constraint_limit_max() {
    const LIMIT_MAX: f32 = 7.0;

    let c = context();
    let [body1, body2] = two_boxes(&c, Static);

    // So fast that it arrives well before 1 second
    c.system.get_body_interface().set_linear_velocity(body2, Vec3::new(10.0, 0.0, 0.0));

    let settings = SliderConstraintSettings { limits_min: 0.0, limits_max: LIMIT_MAX, ..slider() };
    c.create_constraint(body1, body2, &settings);
    c.simulate(1.0, || {});
    check(&c, body2, Vec3::zero(), INITIAL_POS + along_x(LIMIT_MAX));
}

const MOTOR_ACCELERATION: f32 = 2.0;

/// The mass of a box: density * volume.
fn mass() -> f32 {
    cubed(2.0_f32) * 1000.0
}

fn create_velocity_motor(c: &PhysicsTestContext, body1: BodyID, body2: BodyID, target_velocity: f32) {
    let force_limit = mass() * MOTOR_ACCELERATION;
    let motor_settings = MotorSettings::with_limits(ESpringMode::FrequencyAndDamping, 0.0, 0.0, force_limit, 0.0);
    let id = c.create_constraint(body1, body2, &SliderConstraintSettings { motor_settings, ..slider() });
    let set_motor = |constraint: &mut SliderConstraint| {
        constraint.set_motor_state(EMotorState::Velocity);
        constraint.set_target_velocity(target_velocity);
    };
    c.system.with_constraint_as(id, set_motor).unwrap();
}

// CPP: SliderConstraintTests::TestSliderConstraintDriveVelocityStaticVsDynamic
#[test]
fn test_slider_constraint_drive_velocity_static_vs_dynamic() {
    let c = context();
    let [body1, body2] = two_boxes(&c, Static);
    create_velocity_motor(&c, body1, body2, 1.5 * MOTOR_ACCELERATION);

    c.simulate(1.0, || {});
    let expected_vel = MOTOR_ACCELERATION * Vec3::axis_x();
    assert_approx!(expected_vel, c.system.get_body_interface().get_linear_velocity(body2), 1.0e-4);

    // After 0.5 seconds it reaches the target velocity
    c.simulate(1.0, || {});
    let expected_vel = 1.5 * MOTOR_ACCELERATION * Vec3::axis_x();

    // 1.5 s of acceleration and 0.5 s of constant speed
    let expected_pos = c.predict_position(INITIAL_POS, Vec3::zero(), MOTOR_ACCELERATION * Vec3::axis_x(), 1.5);
    check(&c, body2, expected_vel, expected_pos + 0.5 * expected_vel);
}

// CPP: SliderConstraintTests::TestSliderConstraintDriveVelocityDynamicVsDynamic
#[test]
fn test_slider_constraint_drive_velocity_dynamic_vs_dynamic() {
    let c = context();
    c.zero_gravity();
    let [body1, body2] = two_boxes(&c, Dynamic);
    create_velocity_motor(&c, body1, body2, 3.0 * MOTOR_ACCELERATION);

    // The boxes move in opposite directions with the same force: the difference is twice that of the test above
    c.simulate(1.0, || {});
    let expected_vel = MOTOR_ACCELERATION * Vec3::axis_x();
    let bodies = c.system.get_body_interface();
    assert_approx!(-expected_vel, bodies.get_linear_velocity(body1), 1.0e-4);
    assert_approx!(expected_vel, bodies.get_linear_velocity(body2), 1.0e-4);

    // After 0.5 seconds it reaches the target velocity
    c.simulate(1.0, || {});
    let expected_vel = 1.5 * MOTOR_ACCELERATION * Vec3::axis_x();

    // 1.5 s of acceleration and 0.5 s of constant speed
    let acceleration = MOTOR_ACCELERATION * Vec3::axis_x();
    let expected_pos1 = c.predict_position(RVec3::zero(), Vec3::zero(), -acceleration, 1.5) - 0.5 * expected_vel;
    let expected_pos2 = c.predict_position(INITIAL_POS, Vec3::zero(), acceleration, 1.5) + 0.5 * expected_vel;
    check(&c, body1, -expected_vel, expected_pos1);
    check(&c, body2, expected_vel, expected_pos2);
}

fn set_position_motor(c: &PhysicsTestContext, id: ConstraintId, target_position: f32) {
    let set_motor = |constraint: &mut SliderConstraint| {
        constraint.set_motor_state(EMotorState::Position);
        constraint.set_target_position(target_position);
    };
    c.system.with_constraint_as(id, set_motor).unwrap();
}

// CPP: SliderConstraintTests::TestSliderConstraintDrivePosition
#[test]
fn test_slider_constraint_drive_position() {
    let motor_pos = RVec3::new(10.0, 0.0, 0.0);

    let c = context();
    let [body1, body2] = two_boxes(&c, Static);
    let id = c.create_constraint(body1, body2, &slider());
    let distance = motor_pos - INITIAL_POS;
    set_position_motor(&c, id, distance.get_x() as f32);

    c.simulate(2.0, || {});
    check(&c, body2, Vec3::zero(), motor_pos);
}

// CPP: SliderConstraintTests::TestSliderConstraintFriction
#[test]
fn test_slider_constraint_friction() {
    const FRICTION_ACCELERATION: f32 = 2.0;
    const SIMULATION_TIME: f32 = 2.0;
    let initial_velocity = Vec3::new(10.0, 0.0, 0.0);

    let c = context();
    let [body1, body2] = two_boxes(&c, Static);
    c.system.get_body_interface().set_linear_velocity(body2, initial_velocity);
    let settings = SliderConstraintSettings { max_friction_force: mass() * FRICTION_ACCELERATION, ..slider() };
    c.create_constraint(body1, body2, &settings);

    c.simulate(SIMULATION_TIME, || {});
    let expected_vel = initial_velocity - FRICTION_ACCELERATION * SIMULATION_TIME * Vec3::axis_x();
    let acceleration = -FRICTION_ACCELERATION * Vec3::axis_x();
    let expected_pos = c.predict_position(INITIAL_POS, initial_velocity, acceleration, SIMULATION_TIME);
    check(&c, body2, expected_vel, expected_pos);
}

/// Two boxes that sleep and do not touch: activates body `activate` and expects which bodies are active after a step.
fn check_wake_up(motion_types: [EMotionType; 2], activate: usize, expected: [bool; 2]) {
    let c = context();
    let position = |i: usize| RVec3::new(10.0 * i as Real, 0.0, 0.0);
    let ids = [0, 1].map(|i| create_box(&c, position(i), motion_types[i], DontActivate));
    c.create_constraint(ids[0], ids[1], &slider());

    let bodies = c.system.get_body_interface();
    let is_active = || ids.map(|id| bodies.is_active(id));
    assert_eq!(is_active(), [false; 2]);

    // They still sleep after a step
    c.simulate_single_step();
    assert_eq!(is_active(), [false; 2]);

    bodies.activate_body(ids[activate]);
    assert_eq!(is_active(), [activate == 0, activate == 1]);

    c.simulate_single_step();
    assert_eq!(is_active(), expected);
}

// CPP: SliderConstraintTests::TestSliderStaticVsKinematic
#[test]
fn test_slider_static_vs_kinematic() {
    check_wake_up([Static, Kinematic], 1, [false, true]);
}

// CPP: SliderConstraintTests::TestSliderStaticVsDynamic
#[test]
fn test_slider_static_vs_dynamic() {
    check_wake_up([Static, Dynamic], 1, [false, true]);
}

// CPP: SliderConstraintTests::TestSliderKinematicVsDynamic
#[test]
fn test_slider_kinematic_vs_dynamic() {
    check_wake_up([Kinematic, Dynamic], 0, [true, true]);
}

// CPP: SliderConstraintTests::TestSliderKinematicVsKinematic
#[test]
fn test_slider_kinematic_vs_kinematic() {
    check_wake_up([Kinematic, Kinematic], 0, [true, false]);
}

// CPP: SliderConstraintTests::TestSliderDynamicVsDynamic
#[test]
fn test_slider_dynamic_vs_dynamic() {
    check_wake_up([Dynamic, Dynamic], 0, [true, true]);
}

// CPP: SliderConstraintTests::TestSliderReferenceFrame
#[test]
fn test_slider_reference_frame() {
    // Two boxes in a position and orientation without a pattern
    let c = context();
    let create = |position: RVec3, axis: Vec3, angle: f32| {
        let rotation = Quat::rotation(axis.normalized(), angle * JPH_PI);
        let discrete = EMotionQuality::Discrete;
        c.create_box(position, rotation, Dynamic, discrete, layers::MOVING, Vec3::one(), Activate)
    };
    let body1 = create(RVec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 1.0, 1.0), 0.1);
    let body2 = create(RVec3::new(-3.0, -2.0, -1.0), Vec3::new(1.0, 0.0, 1.0), 0.2);
    let bodies = c.system.get_body_interface();

    // The boxes do not collide
    let mut group_filter = GroupFilterTable::new(2);
    group_filter.disable_collision(0, 1);
    let group_filter = Arc::new(group_filter);
    for (i, body) in [body1, body2].into_iter().enumerate() {
        bodies.set_collision_group(
            body,
            CollisionGroup { group_filter: Some(group_filter.clone()), group_id: 0, sub_group_id: i as u32 },
        );
    }

    // The slider connects the centers of mass, turned from XY to YZ
    let transforms = || [body1, body2].map(|body| bodies.get_center_of_mass_transform(body));
    let [t1, t2] = transforms();
    let settings = SliderConstraintSettings {
        point1: t1.get_translation(),
        slider_axis1: t1.get_column3(0),
        normal_axis1: t1.get_column3(1),
        point2: t2.get_translation(),
        slider_axis2: t2.get_column3(1),
        normal_axis2: t2.get_column3(2),
        ..Default::default()
    };
    let id = c.create_constraint(body1, body2, &settings);
    set_position_motor(&c, id, 0.0);

    c.simulate(1.0, || {});

    // Now the centers of mass are at the same position and the rotation differs by XY to YZ
    let [t1, t2] = transforms();
    assert_approx!(t1.get_column3(0), t2.get_column3(1), 1.0e-4);
    assert_approx!(t1.get_column3(1), t2.get_column3(2), 1.0e-4);
    assert_approx!(t1.get_column3(2), t2.get_column3(0), 1.0e-4);
    assert_approx!(t1.get_translation(), t2.get_translation(), 1.0e-2);
}

// CPP: SliderConstraintTests::TestSliderSpring
#[test]
fn test_slider_spring() {
    const FREQUENCY: f32 = 2.0;
    const DAMPING: f32 = 0.1;
    let initial_position = RVec3::new(10.0, 0.0, 0.0);

    for mode in [ESpringMode::StiffnessAndDamping, ESpringMode::FrequencyAndDamping] {
        let context = context();
        let discrete = EMotionQuality::Discrete;
        let body = context.create_sphere(initial_position, 0.5, Dynamic, discrete, layers::MOVING, Activate);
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
        let constraint = SliderConstraintSettings {
            point2: initial_position,
            limits_min: 0.0,
            limits_max: 0.0,
            limits_spring_settings: SpringSettings::new(mode, frequency, damping),
            ..Default::default()
        };
        context.create_constraint(BodyID::INVALID, body, &constraint);

        let (mut x, mut v) = (initial_position.get_x(), 0.0_f32);
        let dt = context.delta_time;
        for _ in 0..120 {
            // Page 32 of "Soft Constraints: Reinventing The Spring", Erin Catto, GDC 2011: an implicit Euler spring
            v = (v - dt * k / m * x as f32) / (1.0 + dt * c / m + square(dt) * k / m);
            x += Real::from(v * dt);

            context.simulate_single_step();

            let position = context.system.get_body_interface().get_position(body);
            assert!((x - position.get_x()).abs() <= 5.0e-6, "{x} is not close to {position:?}");
            assert!(position.get_y().abs() <= 1.0e-6 && position.get_z().abs() <= 1.0e-6);
        }
    }
}

// CPP: SliderConstraintTests::TestConstraintsVsSimulationIslands
#[test]
fn test_constraints_vs_simulation_islands() {
    const INACTIVE: u32 = Body::INACTIVE_INDEX;
    const MOTION_TYPES: [EMotionType; 3] = [Static, Kinematic, Dynamic];
    for m in MOTION_TYPES
        .into_iter()
        .flat_map(|m1| MOTION_TYPES.into_iter().flat_map(move |m2| MOTION_TYPES.map(|m3| [m1, m2, m3])))
    {
        // 3 boxes that are apart
        let c = context();
        let ids = [0, 1, 2].map(|i| {
            let position = RVec3::new(5.0 * i as Real, 0.0, 0.0);
            let (rotation, discrete) = (Quat::identity(), EMotionQuality::Discrete);
            c.create_box(position, rotation, m[i], discrete, layers::MOVING, Vec3::one(), Activate)
        });

        // From 1 to 2 and from 2 to 3
        let settings = SliderConstraintSettings { auto_detect_point: true, ..Default::default() };
        c.create_constraint(ids[0], ids[1], &settings);
        c.create_constraint(ids[1], ids[2], &settings);

        let listener = Arc::new(LoggingContactListener::default());
        c.system.set_contact_listener(Some(listener.clone()));
        c.simulate_single_step();
        assert_eq!(listener.take().len(), 0);

        let [island_index1, island_index2, island_index3] = ids.map(|id| {
            let lock = c.system.get_body_lock_interface().read(id).unwrap();
            let body = lock.body();
            if body.is_static() { INACTIVE } else { body.get_island_index_internal() }
        });

        // The body at one end, that in the middle and that at the other end
        for (motion_type, island, other_end) in
            [(m[0], island_index1, island_index3), (m[2], island_index3, island_index1)]
        {
            match motion_type {
                Dynamic if m[1] == Dynamic => {
                    // Two dynamic bodies are always in the same island
                    assert_ne!(island, INACTIVE);
                    assert_eq!(island, island_index2);
                }
                Dynamic | Kinematic => {
                    // A kinematic body, or a dynamic body with a constraint to one or to a static body, has its own island
                    assert_ne!(island, INACTIVE);
                    assert_ne!(island, island_index2);
                    assert_ne!(island, other_end);
                }
                Static => assert_eq!(island, INACTIVE),
            }
        }
    }
}
