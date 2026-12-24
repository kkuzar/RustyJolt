// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The golden traces of the scenes with tanks, with any number of threads.
#![allow(clippy::useless_conversion)] // `Real` is `f32` or `f64`

#[path = "common/scene.rs"]
mod scene;

use rustyjolt_math::{Quat, RVec3, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use rustyjolt_testkit::Trace;
use std::sync::Arc;

fn check(name: &str) {
    let golden = Trace::load(name);
    for num_threads in [1, 2, 4, 8] {
        if let Err(error) = golden.compare(&scene::trace(name, num_threads, &golden)) {
            panic!("{name} with {num_threads} threads: {error}");
        }
    }
}

#[test]
fn tank_drive() {
    check("TankDrive");
}

#[test]
fn tank_turn() {
    check("TankTurn");
}

/// The public `brake_impulse`, which no trace holds: each track has one wheel on the floor and one that cannot reach it.
#[test]
fn only_the_wheels_on_the_floor_brake() {
    let system = scene::system([16, 64, 64]);
    let add = |half, y: f32, motion| {
        let shape = BoxShape::new(half, 0.05, None).unwrap();
        let layer = ObjectLayer((motion != EMotionType::Static).into());
        let position = RVec3::new(0.0, y.into(), 0.0);
        let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
        system.get_body_interface().create_and_add_body(&settings, EActivation::Activate).unwrap()
    };
    add(Vec3::new(20.0, 0.5, 20.0), -0.5, EMotionType::Static);
    let tank = add(Vec3::new(0.9, 0.2, 2.0), 0.9, EMotionType::Dynamic);

    let wheels = [(0.9, -0.18), (0.9, 2.0), (-0.9, -0.18), (-0.9, 2.0)].map(|(x, y)| {
        let base = WheelSettingsBase { position: Vec3::new(x, y, 0.0), ..Default::default() };
        Some(Arc::new(WheelSettingsTV { base, ..Default::default() }) as Arc<dyn WheelSettings>)
    });
    let mut controller = TrackedVehicleControllerSettings::default();
    for (track, first) in controller.tracks.iter_mut().zip([0, 2]) {
        track.driven_wheel = first;
        track.wheels = vec![first, first + 1];
    }
    let max_brake_torque = controller.tracks[0].max_brake_torque;
    let settings = VehicleConstraintSettings {
        wheels: wheels.into(),
        controller: Some(Arc::new(controller)),
        ..Default::default()
    };
    let mut vehicle = {
        let lock = system.get_body_lock_interface().read(tank).unwrap();
        VehicleConstraint::new(lock.body(), &settings).unwrap()
    };
    let tester = VehicleCollisionTesterRay::new(ObjectLayer(1), Vec3::axis_y(), degrees_to_radians(80.0));
    vehicle.set_vehicle_collision_tester(Arc::new(tester));
    vehicle.get_controller_as_mut::<TrackedVehicleController>().unwrap().set_driver_input(0.0, 1.0, 1.0, 1.0);
    let id = system.add_constraint(Box::new(vehicle));
    system.add_step_listener(Arc::new(VehicleStepListener(id)));
    let delta_time = 1.0 / 60.0;
    assert_eq!(system.update(delta_time, 1, &scene::jobs(1)), EPhysicsUpdateError::NONE);

    let brake_impulses = system.with_constraint_as(id, |vehicle: &mut VehicleConstraint| {
        let controller = vehicle.get_controller_as::<TrackedVehicleController>().unwrap();
        controller.get_wheels().iter().map(|wheel| wheel.brake_impulse).collect::<Vec<_>>()
    });
    // The tracks stand still, so all of the torque goes to the radius that touches
    let impulse = max_brake_torque / WheelSettingsBase::default().radius * delta_time;
    assert_eq!(brake_impulses.unwrap(), [impulse, 0.0, impulse, 0.0]);
}

#[test]
fn tanks() {
    check("Tanks");
}
