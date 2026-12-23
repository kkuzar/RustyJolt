// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::{SoftBodyError, SoftBodySharedSettings};

impl SoftBodySharedSettings {
    /// Finds the faces that give the normal of each skinned vertex.
    pub fn calculate_skinned_constraint_normals(&mut self) -> Result<(), SoftBodyError> {
        todo!()
    }
}
