// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file
#![allow(dead_code)] // Step 0: remove it when the callers exist

use super::step_world::{Step, StepWorld};

/// The job that prepares the next jobs.
pub fn pre_integrate_velocity(world: &StepWorld, step: &Step) {
    todo!()
}

/// The job that moves the bodies and collects those for continuous collision detection.
pub fn integrate_velocity(world: &StepWorld, step: &Step) {
    todo!()
}
