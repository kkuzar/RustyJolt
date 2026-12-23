// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Gear, rack and pinion, and pulley constraints with results that are known without C++, which has no test for them.

#[path = "common/logging_contact_listener.rs"]
#[allow(dead_code)]
mod logging_contact_listener;
#[path = "common/physics_test_context.rs"]
mod physics_test_context;
#[path = "cpp/test_layers.rs"]
#[allow(dead_code)]
mod test_layers;

/// Where `physics_test_context.rs` finds the listener in the tests of C++.
mod contact_listener_tests {
    pub(crate) use crate::logging_contact_listener;
}

use physics_test_context::PhysicsTestContext;
use rustyjolt_math::{Quat, RVec3, Real, Vec3, center_angle_around_zero};
use rustyjolt_physics::*;
use std::panic::{AssertUnwindSafe, catch_unwind};
use test_layers::layers;

const WORLD: BodyID = BodyID::INVALID;

fn context() -> PhysicsTestContext {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    c.zero_gravity();
    c
}

fn create_box(c: &PhysicsTestContext, x: Real, motion_type: EMotionType) -> BodyID {
    let (position, quality) = (RVec3::new(x, 0.0, 0.0), EMotionQuality::Discrete);
    let half_extent = Vec3::new(0.5, 0.5, 0.2);
    c.create_box(position, Quat::identity(), motion_type, quality, layers::MOVING, half_extent, EActivation::Activate)
}

/// A hinge around Z between the world and a body that is `angle` away from the rest position.
fn hinge(c: &PhysicsTestContext, body: BodyID, angle: f32) -> ConstraintId {
    let point = c.system.get_body_interface().get_position(body);
    let (axis, normal) = (Vec3::axis_z(), Vec3::axis_x());
    let settings = HingeConstraintSettings {
        point1: point,
        hinge_axis1: axis,
        normal_axis1: normal,
        point2: point,
        hinge_axis2: axis,
        normal_axis2: Quat::rotation(axis, angle) * normal,
        ..Default::default()
    };
    c.create_constraint(WORLD, body, &settings)
}

fn hinge_reference(c: &PhysicsTestContext, id: ConstraintId) -> HingeReference {
    c.system.with_constraint_as(id, |c: &mut HingeConstraint| c.get_reference()).unwrap()
}

fn angle(c: &PhysicsTestContext, id: ConstraintId) -> f32 {
    c.system.with_constraint_and_bodies(id, |c: &mut HingeConstraint, b1, b2| c.get_current_angle(b1, b2)).unwrap()
}

fn gear_settings(ratio: f32) -> GearConstraintSettings {
    let axis = Vec3::axis_z();
    GearConstraintSettings { hinge_axis1: axis, hinge_axis2: axis, ratio, ..Default::default() }
}

/// The velocities have the ratio of the gears. The hinges remove an error of the angle, also after they are removed.
#[test]
fn gear() {
    for (references, ratio) in [(true, 3.0), (true, -0.5), (false, 3.0)] {
        let c = context();
        let bodies = [0.0, 5.0].map(|x| create_box(&c, x, EMotionType::Dynamic));
        let hinges = [hinge(&c, bodies[0], 0.3), hinge(&c, bodies[1], 0.0)];
        let error = || center_angle_around_zero(angle(&c, hinges[0]) + ratio * angle(&c, hinges[1]));
        let start = error();
        assert!((start.abs() - 0.3).abs() < 1.0e-5);
        let gear = c.create_constraint(bodies[0], bodies[1], &gear_settings(ratio));
        if references {
            let [gear1, gear2] = hinges.map(|id| hinge_reference(&c, id));
            c.system.with_constraint_as(gear, |c: &mut GearConstraint| c.set_constraints(gear1, gear2)).unwrap();
        }
        let interface = c.system.get_body_interface();
        interface.set_angular_velocity(bodies[1], Vec3::new(0.0, 0.0, 2.0));
        for _ in 0..1000 {
            c.simulate_single_step();
        }
        let [w1, w2] = bodies.map(|id| interface.get_angular_velocity(id).get_z());
        assert!(w2.abs() > 0.1 && (w1 + ratio * w2).abs() < 1.0e-4, "{w1} {w2}");
        let expected = if references { 0.0 } else { start };
        assert!((error() - expected).abs() < 1.0e-3, "{references} {ratio}: {}", error());
    }
}

/// The rack moves with the pinion. After a change of the shape the slider and the rack must both know the new center of mass.
#[test]
fn rack_and_pinion() {
    const RATIO: f32 = 2.5;
    const OFFSET: f32 = 0.2;
    for notify in [true, false] {
        let c = context();
        let [pinion, rack] = [0.0, 5.0].map(|x| create_box(&c, x, EMotionType::Dynamic));
        let hinge = hinge(&c, pinion, 0.0);
        let mut settings = SliderConstraintSettings { auto_detect_point: true, ..Default::default() };
        settings.set_slider_axis(Vec3::axis_x());
        let slider = c.create_constraint(WORLD, rack, &settings);
        let settings =
            RackAndPinionConstraintSettings { hinge_axis: Vec3::axis_z(), ratio: RATIO, ..Default::default() };
        let id = c.create_constraint(pinion, rack, &settings);
        let hinge_reference = hinge_reference(&c, hinge);
        let slider_reference = c.system.with_constraint_as(slider, |c: &mut SliderConstraint| c.get_reference());
        let set = |c: &mut RackAndPinionConstraint| c.set_constraints(hinge_reference, slider_reference);
        c.system.with_constraint_as(id, set).unwrap();

        let interface = c.system.get_body_interface();
        let position = |c: &mut SliderConstraint, b1: BodyRef, b2: BodyRef| c.get_current_position(b1, b2);
        let error = || {
            let position = c.system.with_constraint_and_bodies(slider, position).unwrap();
            center_angle_around_zero(angle(&c, hinge) - RATIO * position)
        };
        interface.set_linear_velocity(rack, Vec3::axis_x());
        c.simulate(1.0, || {});
        let (w, v) = (interface.get_angular_velocity(pinion).get_z(), interface.get_linear_velocity(rack).get_x());
        assert!(v > 0.1 && (w - RATIO * v).abs() < 1.0e-4, "{w} {v}");
        assert!(error().abs() < 1.0e-3, "{}", error());

        let delta = Vec3::new(OFFSET, 0.0, 0.0);
        let shape = OffsetCenterOfMassShape::new(interface.get_shape(rack).unwrap(), delta).unwrap();
        interface.set_shape(rack, shape.into(), false, EActivation::Activate).unwrap();
        c.system.with_constraint(slider, |c| c.notify_shape_changed(rack, delta)).unwrap();
        if notify {
            c.system.with_constraint(id, |c| c.notify_shape_changed(rack, delta)).unwrap();
        }
        c.simulate(1.0, || {});
        let expected = if notify { 0.0 } else { RATIO * OFFSET };
        assert!((error().abs() - expected).abs() < 1.0e-3, "{notify} {}", error());
    }
}

/// A rod keeps `length1 + ratio * length2`, and a rope can become shorter. The heavy side goes down.
#[test]
fn pulley() {
    for (ratio, min_length) in [(1.0, 0.0), (3.0, -1.0), (0.5, -1.0)] {
        let c = PhysicsTestContext::new(1.0 / 60.0, 1);
        let bodies = [0.0, 5.0].map(|x| create_box(&c, x, EMotionType::Dynamic));
        let interface = c.system.get_body_interface();
        let [body_point1, body_point2] = bodies.map(|id| interface.get_position(id));
        let up = Vec3::new(0.0, 10.0, 0.0);
        let settings = PulleyConstraintSettings {
            body_point1,
            fixed_point1: body_point1 + up,
            body_point2,
            fixed_point2: body_point2 + up,
            ratio,
            min_length,
            ..Default::default()
        };
        let id = c.create_constraint(bodies[0], bodies[1], &settings);
        let get = |f: fn(&PulleyConstraint) -> f32| c.system.with_constraint_as(id, |c: &mut PulleyConstraint| f(c));
        let length = 10.0 + ratio * 10.0;
        let get_length = || get(PulleyConstraint::get_current_length).unwrap();
        assert_eq!(get(PulleyConstraint::get_min_length), Some(if min_length < 0.0 { length } else { 0.0 }));
        assert_eq!(get(PulleyConstraint::get_max_length), Some(length));
        c.simulate(1.0, || {});
        assert!((get_length() - length).abs() < 2.0e-3, "{ratio}: {}", get_length());
        assert!(get(PulleyConstraint::get_total_lambda_position).unwrap() < 0.0);
        let [v1, v2] = bodies.map(|id| interface.get_linear_velocity(id).get_y());
        assert!((v1 + ratio * v2).abs() < 1.0e-3, "{v1} {v2}");
        assert_eq!(ratio != 1.0, v2.abs() > 0.5);
        assert!(ratio == 1.0 || (v2 > 0.0) == (ratio > 1.0));

        // Upwards both can only move when it is a rope
        bodies.into_iter().for_each(|id| interface.set_linear_velocity(id, Vec3::new(0.0, 5.0, 0.0)));
        c.simulate(0.2, || {});
        assert_eq!((get_length() - length).abs() < 2.0e-3, min_length < 0.0);
        assert!(get_length() < length + 2.0e-3);
    }
}

/// Debug builds assert that both bodies are dynamic. Release builds do not change the other body.
#[test]
fn gear_with_kinematic_body() {
    let c = context();
    let bodies = [(0.0, EMotionType::Dynamic), (5.0, EMotionType::Kinematic)].map(|(x, t)| create_box(&c, x, t));
    let velocity = Vec3::new(0.0, 0.0, 2.0);
    let interface = c.system.get_body_interface();
    interface.set_angular_velocity(bodies[1], velocity);
    c.create_constraint(bodies[0], bodies[1], &gear_settings(1.5));
    let result = catch_unwind(AssertUnwindSafe(|| c.simulate_single_step()));
    assert_eq!(result.is_err(), cfg!(debug_assertions));
    if result.is_ok() {
        assert_eq!(interface.get_angular_velocity(bodies[1]), velocity);
        assert!((interface.get_angular_velocity(bodies[0]).get_z() + 3.0).abs() < 1.0e-2);
    }
}

/// A large value never makes a step endless. Debug builds can assert that an angle or a velocity is not NaN.
#[test]
fn large_values() {
    for value in [1.0e9, 1.0e19, 1.0e30, f32::MAX, f32::INFINITY, f32::NAN] {
        for value in [value, -value] {
            let c = context();
            let bodies = [0.0, 5.0].map(|x| create_box(&c, x, EMotionType::Dynamic));
            let hinges = [hinge(&c, bodies[0], 0.3), hinge(&c, bodies[1], 1.0)];
            let [gear1, gear2] = hinges.map(|id| hinge_reference(&c, id));
            let gear = c.create_constraint(bodies[0], bodies[1], &gear_settings(value));
            c.system.with_constraint_as(gear, |c: &mut GearConstraint| c.set_constraints(gear1, gear2)).unwrap();
            let settings = PulleyConstraintSettings {
                fixed_point1: RVec3::new(0.0, 5.0, 0.0),
                ratio: value,
                max_length: value,
                ..Default::default()
            };
            c.create_constraint(bodies[0], bodies[1], &settings);
            c.system.get_body_interface().set_angular_velocity(bodies[1], Vec3::new(0.0, 0.0, 2.0));
            _ = catch_unwind(AssertUnwindSafe(|| (0..5).for_each(|_| _ = c.simulate_single_step())));
        }
    }
}
