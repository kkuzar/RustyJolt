// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::hair::HairSettings;
use rustyjolt_math::{Mat44, Vec3};

impl HairSettings {
    /// The matrices that move the scalp from the modeled pose. `joint_matrices` are in the space of the model, one for each
    /// of `scalp_inverse_bind_pose`, and `joint_to_hair` transforms from there to the space of the hair.
    pub fn prepare_for_scalp_skinning(&self, joint_to_hair: Mat44, joint_matrices: &[Mat44]) -> Vec<Mat44> {
        todo!()
    }

    /// The vertices of the scalp after skinning, with the arguments of
    /// [`prepare_for_scalp_skinning`](Self::prepare_for_scalp_skinning).
    pub fn skin_scalp_vertices(&self, joint_to_hair: Mat44, joint_matrices: &[Mat44]) -> Vec<Vec3> {
        todo!()
    }
}
