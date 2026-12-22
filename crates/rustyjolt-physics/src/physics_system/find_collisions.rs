// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file
#![allow(dead_code)] // Step 0: remove it when the callers exist

use super::step_world::{Step, StepWorld};
use rustyjolt_core::JobScope;
use std::sync::Arc;

/// The job that finds pairs of bodies and their contacts. `job` is its number, below `max_concurrency`.
pub fn find_collisions(world: &Arc<StepWorld>, step: &Step, job: u32, scope: &JobScope) {
    todo!()
}

/// Starts one more of these jobs if there is work and not all of them run.
pub fn try_spawn_job_find_collisions(world: &Arc<StepWorld>, step: &Step, scope: &JobScope) {
    todo!()
}
