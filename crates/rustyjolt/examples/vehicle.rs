// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! A car with four wheels drives forward.

mod common;

use common::*;
use rustyjolt::math::{Quat, RVec3, Vec3, degrees_to_radians};
use rustyjolt::physics::*;
use std::sync::Arc;

fn main() {
    let world = World::new();
    let system = &world.system;
    let shape = BoxShape::new(Vec3::new(0.9, 0.2, 2.0), DEFAULT_CONVEX_RADIUS, None).unwrap();
    // A low center of mass keeps the car on its wheels
    let shape = OffsetCenterOfMassShape::new(shape.into(), Vec3::new(0.0, -0.2, 0.0)).unwrap();
    let start = RVec3::new(0.0, 1.0, 0.0);
    let mut body = BodyCreationSettings::new(shape, start, Quat::identity(), EMotionType::Dynamic, MOVING);
    body.override_mass_properties = EOverrideMassProperties::CalculateInertia;
    body.mass_properties_override.mass = 1500.0;
    let car = world.add(&body);

    // Left front, right front, left rear, right rear. Only the front wheels steer.
    let wheels = [(0.9, 1.4), (-0.9, 1.4), (0.9, -1.4), (-0.9, -1.4)].map(|(x, z)| {
        let mut wheel = WheelSettingsWV::default();
        wheel.base.position = Vec3::new(x, -0.18, z);
        wheel.max_steer_angle = if z > 0.0 { degrees_to_radians(30.0) } else { 0.0 };
        Some(Arc::new(wheel) as Arc<dyn WheelSettings>)
    });
    // The engine drives the front wheels
    let front = VehicleDifferentialSettings { left_wheel: 0, right_wheel: 1, ..Default::default() };
    let controller = WheeledVehicleControllerSettings { differentials: vec![front], ..Default::default() };
    let settings = VehicleConstraintSettings {
        wheels: wheels.into(),
        controller: Some(Arc::new(controller)),
        ..Default::default()
    };
    let mut vehicle = {
        let lock = system.get_body_lock_interface().read(car).unwrap();
        VehicleConstraint::new(lock.body(), &settings).unwrap()
    };
    // Finds the ground below the wheels
    let tester = VehicleCollisionTesterRay::new(MOVING, Vec3::axis_y(), degrees_to_radians(80.0));
    vehicle.set_vehicle_collision_tester(Arc::new(tester));
    let id = system.add_constraint(Box::new(vehicle));
    system.add_step_listener(Arc::new(VehicleStepListener(id)));

    system.with_constraint_as(id, |vehicle: &mut VehicleConstraint| {
        // Full throttle, no steering, no brakes
        vehicle.get_controller_as_mut::<WheeledVehicleController>().unwrap().set_driver_input(1.0, 0.0, 0.0, 0.0);
    });
    for _ in 0..180 {
        world.step();
    }

    let position = system.get_body_interface().get_position(car);
    println!("The car is at {position:?}");
    assert!(position[2] > 5.0 && position[0].abs() < 0.5 && position[1] > 0.3);
}
