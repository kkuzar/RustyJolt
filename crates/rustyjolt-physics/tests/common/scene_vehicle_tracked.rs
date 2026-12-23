// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The tracked controller of the command `vehicle`, as `oracle/src/SceneVehicleTracked.h`.
//!
//! - `wheel ... -- friction longitudinal lateral`
//! - `controller engine max_torque min_rpm max_rpm`
//! - `controller transmission auto|manual`
//! - `controller track t driven_wheel inertia angular_damping max_brake_torque differential_ratio wheels...`
//! - `vehicle_input v drive forward left_ratio right_ratio brake`
//! - `vehicle_input v gear gear clutch_friction`
//! - `vehicle_input v spin left right`: sets the angular velocities of the tracks.
//!
//! All that is not given has the default of C++.

use super::Line;
use super::scene_vehicle::SceneWheel;
use rustyjolt_physics::*;
use std::sync::Arc;

pub(super) fn settings(
    wheels: &[SceneWheel],
    lines: &[Vec<String>],
) -> (Vec<Arc<dyn WheelSettings>>, Arc<dyn VehicleControllerSettings>) {
    let wheels = wheels
        .iter()
        .map(|wheel| {
            let mut settings = WheelSettingsTV { base: wheel.base.clone(), ..Default::default() };
            let mut line = Line(wheel.words.iter());
            while let Some(word) = line.0.next() {
                assert_eq!(word, "friction");
                settings.longitudinal_friction = line.get();
                settings.lateral_friction = line.get();
            }
            Arc::new(settings) as Arc<dyn WheelSettings>
        })
        .collect();

    let mut controller = TrackedVehicleControllerSettings::default();
    for words in lines {
        let mut line = Line(words.iter());
        match line.word() {
            "engine" => {
                controller.engine.max_torque = line.get();
                controller.engine.min_rpm = line.get();
                controller.engine.max_rpm = line.get();
            }
            "transmission" => {
                controller.transmission.mode = match line.word() {
                    "auto" => ETransmissionMode::Auto,
                    "manual" => ETransmissionMode::Manual,
                    word => panic!("unknown mode {word}"),
                }
            }
            "track" => {
                let track = &mut controller.tracks[line.get::<usize>()];
                track.driven_wheel = line.get();
                track.inertia = line.get();
                track.angular_damping = line.get();
                track.max_brake_torque = line.get();
                track.differential_ratio = line.get();
                track.wheels = line.0.by_ref().map(|w| w.parse().expect("a wheel")).collect();
            }
            word => panic!("unknown controller line {word}"),
        }
    }
    (wheels, Arc::new(controller))
}

pub(super) fn input(vehicle: &mut VehicleConstraint, line: &mut Line) {
    let controller = vehicle.get_controller_as_mut::<TrackedVehicleController>().expect("a tracked controller");
    match line.word() {
        "drive" => controller.set_driver_input(line.get(), line.get(), line.get(), line.get()),
        "gear" => controller.get_transmission_mut().set(line.get(), line.get()),
        "spin" => controller.get_tracks_mut().iter_mut().for_each(|track| track.angular_velocity = line.get()),
        word => panic!("unknown input {word}"),
    }
}
