// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the scenes of motorcycles cannot do.

#[path = "common/logging_contact_listener.rs"]
#[allow(dead_code)]
mod logging_contact_listener;
#[path = "common/physics_test_context.rs"]
mod physics_test_context;
// The path by which the context uses the listener
mod contact_listener_tests {
    pub(crate) use crate::logging_contact_listener;
}
#[path = "cpp/test_layers.rs"]
#[allow(dead_code)]
mod test_layers;

use physics_test_context::PhysicsTestContext;
use rustyjolt_math::{Quat, RVec3, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use std::sync::Arc;
use test_layers::layers;

/// Only a steer angle of the user on a wheel that does not steer shows that the wheeled part sets the angles first.
#[test]
fn steer_angle_of_a_fixed_wheel_returns_to_zero() {
    let c = PhysicsTestContext::default();
    c.create_floor();
    let shape = BoxShape::new(Vec3::new(0.2, 0.3, 0.4), DEFAULT_CONVEX_RADIUS, None).unwrap();
    let position = RVec3::new(0.0, 1.0, 0.0);
    let settings = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, layers::MOVING);
    let body = c.create_body(&settings, EActivation::Activate);

    let wheels = [(0.75, 0.5), (-0.75, 0.0)].map(|(z, max_steer_angle)| {
        let mut wheel = WheelSettingsWV { max_steer_angle, ..Default::default() };
        wheel.base.position = Vec3::new(0.0, -0.27, z);
        Some(Arc::new(wheel) as Arc<dyn WheelSettings>)
    });
    let mut controller = MotorcycleControllerSettings::default();
    controller.base.differentials =
        vec![VehicleDifferentialSettings { left_wheel: -1, right_wheel: 1, ..Default::default() }];
    let vehicle = VehicleConstraintSettings {
        wheels: wheels.into(),
        controller: Some(Arc::new(controller)),
        ..Default::default()
    };
    let mut constraint = {
        let lock = c.system.get_body_lock_interface().read(body).unwrap();
        VehicleConstraint::new(lock.body(), &vehicle).unwrap()
    };
    let tester = VehicleCollisionTesterRay::new(layers::MOVING, Vec3::axis_y(), degrees_to_radians(80.0));
    constraint.set_vehicle_collision_tester(Arc::new(tester));
    let id = c.system.add_constraint(Box::new(constraint));
    c.system.add_step_listener(Arc::new(VehicleStepListener(id)));

    c.system.with_constraint_as(id, |v: &mut VehicleConstraint| v.get_wheels_mut()[1].set_steer_angle(0.4)).unwrap();
    let _ = c.simulate_single_step();
    let angle = c.system.with_constraint_as(id, |v: &mut VehicleConstraint| v.get_wheels()[1].get_steer_angle());
    assert_eq!(angle, Some(0.0));
}
