// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file
#![allow(dead_code)] // Step 0: remove it when the callers exist

use super::step_world::{Step, StepWorld};
use crate::BodyID;

/// Bodies that go to sleep, collected to lock the list of active bodies less often. C++ calls it `BodiesToSleep`.
#[derive(Default)]
pub struct BodiesToSleep(Vec<BodyID>);

impl BodiesToSleep {
    /// Puts all bodies to sleep. Call it at the end of the job.
    pub fn flush(&mut self, world: &StepWorld) {
        todo!()
    }
}

/// After the last position iteration of an island: updates the bounding boxes, and finds out if the island can sleep.
pub fn check_sleep_and_update_bounds(world: &StepWorld, step: &Step, island: u32, to_sleep: &mut BodiesToSleep) {
    todo!()
}
