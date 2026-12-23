// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::shaders::HairSkinVertices;
use rustyjolt_compute::cpu::Threads;
use rustyjolt_compute::hlsl::{Float3, mat44_mul_3x4_vec3};

pub(super) fn skin_vertices(s: &mut HairSkinVertices, threads: Threads) {
    let num_weights = s.context.num_skin_weights_per_vertex;
    for vtx in threads.x() {
        if vtx >= s.context.num_skin_vertices {
            continue;
        }

        // Skin the vertex
        let mut v = Float3::default();
        let start = vtx.wrapping_mul(num_weights);
        for w in start..start.wrapping_add(num_weights) {
            let sw = s.scalp_skin_weights.get(w);
            if sw.weight > 0.0 {
                let joint = s.scalp_joint_matrices.get(sw.joint_idx);
                v += sw.weight * mat44_mul_3x4_vec3(&joint, s.scalp_vertices.get(vtx));
            }
        }
        s.scalp_vertices_out.set(vtx, v);
    }
}
