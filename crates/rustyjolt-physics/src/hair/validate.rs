// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::{HairError, HairSettings};

impl HairSettings {
    /// Checks all members, also those that `init` has calculated. After this no index of the shaders is out of range.
    /// Not in C++.
    pub fn validate(&self) -> Result<(), HairError> {
        todo!()
    }
}
