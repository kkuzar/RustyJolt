// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::step_world::{Step, StepWorld};
use rustyjolt_core::JobScope;
use rustyjolt_core::sync::Ordering::Release;
use std::sync::Arc;

/// The number of active bodies that a job takes at once.
pub const ACTIVE_BODIES_BATCH_SIZE: u32 = 16;

/// The job that finds pairs of bodies and their contacts. `job` is its number, below `max_concurrency`.
pub fn find_collisions(_world: &Arc<StepWorld>, step: &Step, job: u32, _scope: &JobScope) {
    // PR-051: here only the end of the job
    step.active_find_collision_jobs.0.fetch_and(!(1 << job), Release);
    step.jobs.update_broad_phase_finalize.remove_dependency();
    step.jobs.finalize_islands.remove_dependency();
}
