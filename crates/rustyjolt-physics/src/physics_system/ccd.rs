// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file
#![allow(dead_code)] // Step 0: remove it when the callers exist

use super::step_world::{Step, StepWorld};
use rustyjolt_core::JobScope;
use std::sync::Arc;

/// The job that takes the bodies for continuous collision detection and starts the jobs that cast them.
pub fn post_integrate_velocity(world: &Arc<StepWorld>, step: &Step, scope: &JobScope) {
    todo!()
}

/// The job that casts bodies.
pub fn find_ccd_contacts(world: &StepWorld, step: &Step) {
    todo!()
}

/// The job that moves these bodies until their hit, and changes their velocities.
pub fn resolve_ccd_contacts(world: &StepWorld, step: &Step) {
    todo!()
}
