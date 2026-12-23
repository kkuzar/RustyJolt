// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `SoftBodyMotionProperties::SkinVertices`.

use crate::soft_body::{SoftBodyError, SoftBodyMotionProperties};
use rustyjolt_math::{Mat44, RMat44, Vec3};

impl SoftBodyMotionProperties {
    /// Moves the skinned positions to the pose of the joints, which are relative to `center_of_mass_transform`. The
    /// first call must have `hard_skin_all`, or the skinned positions before it are not those of the vertices, as in
    /// C++. `Err`, without a change, when a joint of the settings is not in `joint_matrices`.
    pub fn skin_vertices(
        &mut self,
        center_of_mass_transform: RMat44,
        joint_matrices: &[Mat44],
        hard_skin_all: bool,
    ) -> Result<(), SoftBodyError> {
        let settings = &*self.settings;
        let skin_matrices = (settings.inv_bind_matrices.iter())
            .map(|b| joint_matrices.get(b.joint_index as usize).map(|&joint| joint * b.inv_bind))
            .collect::<Option<Vec<_>>>()
            .ok_or_else(|| SoftBodyError("A joint of an inverse bind matrix is not in the joint matrices".into()))?;

        self.skin_state_transform = center_of_mass_transform;
        for s in &settings.skinned_constraints {
            let bind_pos = Vec3::from(settings.vertices[s.vertex as usize].position);
            let mut pos = Vec3::zero();
            // The first weight of 0 ends the list
            for w in s.weights.iter().take_while(|w| w.weight != 0.0) {
                pos += w.weight * (skin_matrices[w.inv_bind_index as usize] * bind_pos);
            }
            let state = &mut self.skin_state[s.vertex as usize];
            state.previous_position = state.position;
            state.position = pos;
        }

        for s in &settings.skinned_constraints {
            let (start, num) = ((s.normal_info & 0xff_ffff) as usize, (s.normal_info >> 24) as usize);
            let mut normal = Vec3::zero();
            for &face in &settings.skinned_constraint_normals[start..start + num] {
                let [v0, v1, v2] = settings.faces[face as usize].vertex.map(|v| self.skin_state[v as usize].position);
                normal += (v1 - v0).cross(v2 - v0).normalized_or(Vec3::zero());
            }
            self.skin_state[s.vertex as usize].normal = normal.normalized_or(Vec3::zero());
        }

        if hard_skin_all {
            for s in &settings.skinned_constraints {
                let state = &mut self.skin_state[s.vertex as usize];
                state.previous_position = state.position;
                let vertex = &mut self.vertices[s.vertex as usize];
                (vertex.position, vertex.velocity) = (state.position, Vec3::zero());
            }
        } else if !self.enable_skin_constraints {
            // The kinematic vertices, because the update does not solve the skin constraints
            for s in settings.skinned_constraints.iter().filter(|s| s.max_distance == 0.0) {
                self.vertices[s.vertex as usize].position = self.skin_state[s.vertex as usize].position;
            }
        }
        self.skin_state_previous_position_valid = true;
        Ok(())
    }
}
