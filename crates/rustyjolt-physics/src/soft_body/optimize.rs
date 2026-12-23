// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::{OptimizationResults, SoftBodyError, SoftBodySharedSettings};

impl SoftBodySharedSettings {
    /// Puts the constraints into groups that can run in parallel. The indices of the constraints change.
    pub fn optimize(&mut self) -> Result<OptimizationResults, SoftBodyError> {
        todo!()
    }
}
