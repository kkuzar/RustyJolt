// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The motorcycle controller of the command `vehicle`, as `oracle/src/SceneVehicleMotorcycle.h`.
//!
//! `settings` makes the settings of the wheels and of the controller for the command `vehicle`: `wheels` has the common
//! values of each wheel and the words after `--`, `lines` the words of each command `controller`. `input` reads the
//! rest of the command `vehicle_input`. The words of the wheels, the other lines and the other inputs are those of the
//! wheeled controller.
//!
//! - `controller lean max_angle constant damping integration decay smoothing`
//! - `vehicle_input v lean on limit`: the lean controller and the steering limit, 0 or 1.
//! - `vehicle_input v spring constant damping integration decay smoothing`

use super::Line;
use super::scene_vehicle::SceneWheel;
use super::scene_vehicle_wheeled as wheeled;
use rustyjolt_physics::*;
use std::sync::Arc;

pub(super) fn settings(
    wheels: &[SceneWheel],
    lines: &[Vec<String>],
) -> (Vec<Arc<dyn WheelSettings>>, Arc<dyn VehicleControllerSettings>) {
    let wheels =
        wheels.iter().map(|wheel| Arc::new(wheeled::wheel_settings(wheel)) as Arc<dyn WheelSettings>).collect();
    let (lean, other): (Vec<_>, Vec<_>) = lines.iter().cloned().partition(|words| words[0] == "lean");
    let mut settings =
        MotorcycleControllerSettings { base: wheeled::controller_settings(&other), ..Default::default() };
    for words in &lean {
        let mut line = Line(words[1..].iter());
        settings.max_lean_angle = line.get();
        settings.lean_spring_constant = line.get();
        settings.lean_spring_damping = line.get();
        settings.lean_spring_integration_coefficient = line.get();
        settings.lean_spring_integration_coefficient_decay = line.get();
        settings.lean_smoothing_factor = line.get();
    }
    (wheels, Arc::new(settings))
}

pub(super) fn input(vehicle: &mut VehicleConstraint, line: &mut Line) {
    let controller = vehicle.get_controller_as_mut::<MotorcycleController>().expect("a motorcycle controller");
    match Line(line.0.clone()).word() {
        "lean" => {
            line.word();
            controller.enable_lean_controller(line.get::<u32>() != 0);
            controller.enable_lean_steering_limit(line.get::<u32>() != 0);
        }
        "spring" => {
            line.word();
            controller.set_lean_spring_constant(line.get());
            controller.set_lean_spring_damping(line.get());
            controller.set_lean_spring_integration_coefficient(line.get());
            controller.set_lean_spring_integration_coefficient_decay(line.get());
            controller.set_lean_smoothing_factor(line.get());
        }
        _ => wheeled::controller_input(controller, line),
    }
}
