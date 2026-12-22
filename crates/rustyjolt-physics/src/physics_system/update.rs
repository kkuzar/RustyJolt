// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file
#![allow(dead_code)] // Step 0: remove it when the callers exist

//! `PhysicsSystem::update`: the locks, the graph of the jobs, and what happens after a panic.

// Step 0: after the merge of the manifold cache add here
//     #[must_use]
//     pub fn update(&self, delta_time: f32, collision_steps: u32, jobs: &Arc<dyn JobSystem>) -> EPhysicsUpdateError
// and change the errors from `u32` to `EPhysicsUpdateError`

use super::step_world::{Step, StepWorld};

/// The job that calls the step listeners.
pub fn step_listeners(world: &StepWorld, step: &Step) {
    todo!()
}

/// The job that finds the active constraints.
pub fn determine_active_constraints(world: &StepWorld, step: &Step) {
    todo!()
}

/// The job that links the bodies of constraints.
pub fn build_islands_from_constraints(world: &StepWorld, step: &Step) {
    todo!()
}

/// The job that makes the islands after all contacts were found.
pub fn finalize_islands(world: &StepWorld, step: &Step) {
    todo!()
}

/// The job that gives each body its island, for drawing.
pub fn body_set_island_index(world: &StepWorld, step: &Step) {
    todo!()
}

/// The job that calls the contact listener for contacts that are gone.
pub fn contact_removed_callbacks(world: &StepWorld, step: &Step) {
    todo!()
}
