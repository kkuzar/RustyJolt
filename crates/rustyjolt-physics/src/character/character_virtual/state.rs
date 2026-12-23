// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use std::io::Result;

impl CharacterVirtual {
    /// Saves the ground, the movement and the contacts with a collision.
    pub fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }

    /// Restores what [`save_state`](Self::save_state) saved.
    pub fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }
}
