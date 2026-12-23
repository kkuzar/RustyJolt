// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::shaders::HairCalculateRenderPositions;
use crate::hair::structs::HAIR_NUM_SVERTEX_INFLUENCES;
use rustyjolt_compute::cpu::Threads;
use rustyjolt_compute::hlsl::{Float3, quat_mul_vec3};

pub(super) fn calculate_render_positions(s: &mut HairCalculateRenderPositions, threads: Threads) {
    const NUM_INFLUENCES: u32 = HAIR_NUM_SVERTEX_INFLUENCES as u32;
    for vtx in threads.x() {
        if vtx >= s.context.num_render_vertices {
            continue;
        }

        // Calculating resulting render position. C++: `SkinRenderVertex`
        let mut out_position = Float3::default();
        let start = vtx.wrapping_mul(NUM_INFLUENCES);
        for idx in start..start.wrapping_add(NUM_INFLUENCES) {
            let inf = s.svertex_influences.get(idx);
            let sim_vtx = s.positions.get(inf.vertex_index);
            out_position += inf.weight * (sim_vtx.position + quat_mul_vec3(sim_vtx.rotation, inf.relative_position));
        }

        // Copy the vertex position to the output buffer
        s.render_positions.set(vtx, out_position);
    }
}
