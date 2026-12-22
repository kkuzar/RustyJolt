// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use std::io::Result;

impl PhysicsSystem {
    /// Saves the state of the simulation, to return to it later in the same world.
    pub fn save_state(
        &self,
        stream: &mut StateRecorder,
        state: EStateRecorderState,
        filter: Option<&dyn StateRecorderFilter>,
    ) -> Result<()> {
        todo!()
    }

    /// Restores what [`save_state`](Self::save_state) saved. Bodies and constraints must be the same. After an error
    /// the world is partly restored.
    pub fn restore_state(&self, stream: &mut StateRecorder, filter: Option<&dyn StateRecorderFilter>) -> Result<()> {
        todo!()
    }

    /// Saves one body. `Err` when it does not exist.
    pub fn save_body_state(&self, id: BodyID, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }

    /// Restores one body, also in the broad phase.
    pub fn restore_body_state(&self, id: BodyID, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }
}
