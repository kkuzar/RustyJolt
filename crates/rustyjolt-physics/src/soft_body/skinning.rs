// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `SoftBodyMotionProperties::SkinVertices`.

#![expect(unused_variables)] // S5

use crate::soft_body::{SoftBodyError, SoftBodyMotionProperties};
use rustyjolt_math::{Mat44, RMat44};

impl SoftBodyMotionProperties {
    /// Moves the skinned positions to the pose of the joints. The first call must have `hard_skin_all`, or the skinned
    /// vertices become not a number, as in C++. `Err` when a joint of the settings is not in `joint_matrices`.
    pub fn skin_vertices(
        &mut self,
        center_of_mass_transform: RMat44,
        joint_matrices: &[Mat44],
        hard_skin_all: bool,
    ) -> Result<(), SoftBodyError> {
        todo!()
    }
}
