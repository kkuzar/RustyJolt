// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The jobs of the soft bodies: prepare, collide, simulate and finalize.

use super::step_world::{Step, StepWorld};
use rustyjolt_core::JobScope;
use std::sync::Arc;

/// S9: soft bodies do not move yet.
pub(super) fn prepare(_world: &Arc<StepWorld>, step: &Step, _scope: &JobScope) {
    if !step.is_last {
        step.jobs.start_next_step.remove_dependency();
    }
}
