// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The wheeled controller of the command `vehicle`, as `oracle/src/SceneVehicleWheeled.h`.
//!
//! `settings` makes the settings of the wheels and of the controller for the command `vehicle`: `wheels` has the common
//! values of each wheel and the words after `--`, `lines` the words of each command `controller`. `input` reads the
//! rest of the command `vehicle_input`.
//!
//! - Words of a wheel: `inertia v`, `damping v`, `steer angle`, `longitudinal n x y ...`, `lateral n x y ...` (the
//!   friction curves, n points), `brake torque`, `handbrake torque`.
//! - `controller engine max_torque min_rpm max_rpm inertia damping`
//! - `controller transmission auto|manual switch_time release_time latency shift_up shift_down clutch_strength`
//! - `controller gears|reverse n ratio ...`
//! - `controller differential left right ratio split limited_slip torque_ratio`
//! - `controller limited_slip ratio`: between the differentials.
//! - `vehicle_input v forward right brake hand_brake [gear clutch_friction]`, and `vehicle_input v tire factor`: the
//!   tires can have `factor` times their longitudinal impulse.

use super::Line;
use super::scene_vehicle::SceneWheel;
use rustyjolt_physics::*;
use rustyjolt_stream::LinearCurve;
use std::sync::Arc;

fn curve(line: &mut Line) -> LinearCurve {
    let mut curve = LinearCurve::default();
    for _ in 0..line.get() {
        curve.add_point(line.get(), line.get());
    }
    curve
}

pub(super) fn wheel_settings(wheel: &SceneWheel) -> WheelSettingsWV {
    let mut settings = WheelSettingsWV { base: wheel.base.clone(), ..Default::default() };
    let mut line = Line(wheel.words.iter());
    while let Some(word) = line.0.next() {
        match word.as_str() {
            "inertia" => settings.inertia = line.get(),
            "damping" => settings.angular_damping = line.get(),
            "steer" => settings.max_steer_angle = line.get(),
            "longitudinal" => settings.longitudinal_friction = curve(&mut line),
            "lateral" => settings.lateral_friction = curve(&mut line),
            "brake" => settings.max_brake_torque = line.get(),
            "handbrake" => settings.max_hand_brake_torque = line.get(),
            _ => panic!("unknown word {word}"),
        }
    }
    settings
}

pub(super) fn controller_settings(lines: &[Vec<String>]) -> WheeledVehicleControllerSettings {
    let mut settings = WheeledVehicleControllerSettings::default();
    for words in lines {
        let mut line = Line(words.iter());
        match line.word() {
            "engine" => {
                let engine = &mut settings.engine;
                engine.max_torque = line.get();
                engine.min_rpm = line.get();
                engine.max_rpm = line.get();
                engine.inertia = line.get();
                engine.angular_damping = line.get();
            }
            "transmission" => {
                let t = &mut settings.transmission;
                t.mode = match line.word() {
                    "auto" => ETransmissionMode::Auto,
                    "manual" => ETransmissionMode::Manual,
                    word => panic!("unknown mode {word}"),
                };
                t.switch_time = line.get();
                t.clutch_release_time = line.get();
                t.switch_latency = line.get();
                t.shift_up_rpm = line.get();
                t.shift_down_rpm = line.get();
                t.clutch_strength = line.get();
            }
            "gears" => settings.transmission.gear_ratios = (0..line.get()).map(|_| line.get()).collect(),
            "reverse" => settings.transmission.reverse_gear_ratios = (0..line.get()).map(|_| line.get()).collect(),
            "differential" => settings.differentials.push(VehicleDifferentialSettings {
                left_wheel: line.get(),
                right_wheel: line.get(),
                differential_ratio: line.get(),
                left_right_split: line.get(),
                limited_slip_ratio: line.get(),
                engine_torque_ratio: line.get(),
            }),
            "limited_slip" => settings.differential_limited_slip_ratio = line.get(),
            word => panic!("unknown word {word}"),
        }
    }
    settings
}

pub(super) fn settings(
    wheels: &[SceneWheel],
    lines: &[Vec<String>],
) -> (Vec<Arc<dyn WheelSettings>>, Arc<dyn VehicleControllerSettings>) {
    let wheels = wheels.iter().map(|wheel| Arc::new(wheel_settings(wheel)) as Arc<dyn WheelSettings>).collect();
    (wheels, Arc::new(controller_settings(lines)))
}

pub(super) fn controller_input(controller: &mut WheeledVehicleController, line: &mut Line) {
    let mut rest = Line(line.0.clone());
    if rest.word() == "tire" {
        line.word();
        let factor: f32 = line.get();
        controller.set_tire_max_impulse_callback(Box::new(
            move |_, longitudinal, lateral, suspension, friction1, friction2, _, _, _| {
                *longitudinal = factor * friction1 * suspension;
                *lateral = friction2 * suspension;
            },
        ));
        return;
    }
    controller.set_driver_input(line.get(), line.get(), line.get(), line.get());
    if line.0.len() > 0 {
        let gear = line.get();
        controller.get_transmission_mut().set(gear, line.get());
    }
}

pub(super) fn input(vehicle: &mut VehicleConstraint, line: &mut Line) {
    controller_input(vehicle.get_controller_as_mut().expect("a wheeled controller"), line);
}
