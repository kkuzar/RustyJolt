// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::step_world::{Step, StepWorld};
use rustyjolt_core::JobScope;
use std::sync::Arc;

/// The job that takes the bodies for continuous collision detection and starts the jobs that cast them.
pub fn post_integrate_velocity(_world: &Arc<StepWorld>, step: &Step, _scope: &JobScope) {
    // PR-052: here only the case that there are no such bodies
    step.jobs.contact_removed_callbacks.remove_dependency();
}

/// The job that moves these bodies until their hit, and changes their velocities.
pub fn resolve_ccd_contacts(_world: &StepWorld, _step: &Step) {
    // PR-052
}
