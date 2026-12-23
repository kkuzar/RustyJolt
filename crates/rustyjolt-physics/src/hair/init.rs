// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::{HairError, HairSettings};

impl HairSettings {
    /// Calculates all other members from the strands, the scalp and the materials. Returns the largest squared distance of
    /// a root to the scalp, which shows if the hair fits. It can be called again after a change.
    pub fn init(&mut self) -> Result<f32, HairError> {
        todo!()
    }
}
