// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Vehicles.

#[cfg(feature = "debug-renderer")]
mod draw;
mod motorcycle_controller;
mod tracked_vehicle_controller;
mod vehicle_anti_roll_bar;
mod vehicle_collision_tester;
mod vehicle_collision_tester_cast_cylinder;
mod vehicle_collision_tester_cast_sphere;
mod vehicle_collision_tester_ray;
mod vehicle_constraint;
mod vehicle_constraint_settings;
mod vehicle_controller;
mod vehicle_differential;
mod vehicle_engine;
mod vehicle_track;
mod vehicle_transmission;
mod wheel;
mod wheeled_vehicle_controller;

// Some are empty until their package is merged. Remove the attribute then
#[allow(unused_imports)]
pub use {
    motorcycle_controller::*, tracked_vehicle_controller::*, vehicle_anti_roll_bar::*, vehicle_collision_tester::*,
    vehicle_collision_tester_cast_cylinder::*, vehicle_collision_tester_cast_sphere::*,
    vehicle_collision_tester_ray::*, vehicle_constraint::*, vehicle_constraint_settings::*, vehicle_controller::*,
    vehicle_differential::*, vehicle_engine::*, vehicle_track::*, vehicle_transmission::*, wheel::*,
    wheeled_vehicle_controller::*,
};
