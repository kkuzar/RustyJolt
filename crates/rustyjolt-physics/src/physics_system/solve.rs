// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file
#![allow(dead_code)] // Step 0: remove it when the callers exist

use super::step_world::{Step, StepWorld};
use rustyjolt_core::JobScope;

/// The job that sets up the constraints.
pub fn setup_velocity_constraints(world: &StepWorld, step: &Step) {
    todo!()
}

/// The job that solves the velocities of islands. It waits for batches, so it needs the scope to stop after a panic.
pub fn solve_velocity_constraints(world: &StepWorld, step: &Step, scope: &JobScope) {
    todo!()
}

/// The job that solves the positions of islands.
pub fn solve_position_constraints(world: &StepWorld, step: &Step, scope: &JobScope) {
    todo!()
}
