// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::{SoftBodyError, SoftBodySharedSettings};

impl SoftBodySharedSettings {
    /// Checks that a soft body can use the settings: the indices, the groups of `optimize` and the numbers. C++ does not
    /// check this.
    pub fn validate(&self) -> Result<(), SoftBodyError> {
        todo!()
    }
}
