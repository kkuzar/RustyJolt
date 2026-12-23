// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::{SoftBodyError, SoftBodySharedSettings};

impl SoftBodySharedSettings {
    /// Sets the lengths, masses and rotations of the rods. It can swap the vertices of a rod that points against the rod
    /// to which a bend twist constraint connects it.
    pub fn calculate_rod_properties(&mut self) -> Result<(), SoftBodyError> {
        todo!()
    }
}
