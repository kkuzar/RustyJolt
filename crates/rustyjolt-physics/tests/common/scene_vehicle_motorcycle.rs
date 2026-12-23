// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The motorcycle controller of the command `vehicle`, as `oracle/src/SceneVehicleMotorcycle.h`.
//!
//! `settings` makes the settings of the wheels and of the controller for the command `vehicle`: `wheels` has the common
//! values of each wheel and the words after `--`, `lines` the words of each command `controller`. `input` reads the
//! rest of the command `vehicle_input`.

use super::Line;
use super::scene_vehicle::SceneWheel;
use rustyjolt_physics::*;
use std::sync::Arc;

pub(super) fn settings(
    _wheels: &[SceneWheel],
    _lines: &[Vec<String>],
) -> (Vec<Arc<dyn WheelSettings>>, Arc<dyn VehicleControllerSettings>) {
    todo!("J12")
}

pub(super) fn input(_vehicle: &mut VehicleConstraint, _line: &mut Line) {
    todo!("J12")
}
