// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `HairSettings::PrepareForScalpSkinning` and `SkinScalpVertices`

use crate::hair::HairSettings;
use rustyjolt_math::{Mat44, Vec3};

impl HairSettings {
    /// The matrices that move the scalp from the modeled pose. `joint_matrices` are in the space of the model, one for each
    /// of `scalp_inverse_bind_pose`, and `joint_to_hair` transforms from there to the space of the hair.
    ///
    /// With too few matrices the result is short too.
    pub fn prepare_for_scalp_skinning(&self, joint_to_hair: Mat44, joint_matrices: &[Mat44]) -> Vec<Mat44> {
        let joints = joint_matrices.iter().zip(&self.scalp_inverse_bind_pose);
        joints.map(|(&joint, &inverse_bind_pose)| joint_to_hair * joint * inverse_bind_pose).collect()
    }

    /// The vertices of the scalp after skinning, with the arguments of
    /// [`prepare_for_scalp_skinning`](Self::prepare_for_scalp_skinning).
    ///
    /// A weight that is missing, or whose joint has no matrix, does nothing.
    pub fn skin_scalp_vertices(&self, joint_to_hair: Mat44, joint_matrices: &[Mat44]) -> Vec<Vec3> {
        let joint_matrices = self.prepare_for_scalp_skinning(joint_to_hair, joint_matrices);
        let num_weights = self.scalp_num_skin_weights_per_vertex as usize;

        self.scalp_vertices
            .iter()
            .enumerate()
            .map(|(i, &vertex)| {
                let weights = self.scalp_skin_weights.iter().skip(i.saturating_mul(num_weights)).take(num_weights);
                weights.filter(|w| w.weight > 0.0).fold(Vec3::zero(), |v, w| {
                    match joint_matrices.get(w.joint_idx as usize) {
                        Some(&joint) => v + w.weight * joint * Vec3::from(vertex),
                        None => v,
                    }
                })
            })
            .collect()
    }
}
