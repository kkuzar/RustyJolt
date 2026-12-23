// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::shaders::HairSkinRoots;
use crate::hair::structs::{HairGlobalPoseTransform, HairPosition};
use rustyjolt_compute::cpu::Threads;
use rustyjolt_compute::hlsl::{
    mat44_mul_3x3_vec3, quat_conjugate, quat_decompress, quat_from_mat33, quat_mul_quat, quat_mul_vec3,
};

pub(super) fn skin_roots(s: &mut HairSkinRoots, threads: Threads) {
    let scalp_to_head = s.context.scalp_to_head;
    for strand_idx in threads.x() {
        if strand_idx >= s.context.num_strands {
            continue;
        }

        let sp = s.skin_points.get(strand_idx);

        // Get the vertices of the attached triangle
        let tri_idx = sp.triangle_index.wrapping_mul(3);
        let [v0, v1, v2] = [0, 1, 2].map(|corner| {
            let vertex = s.scalp_triangles.get(tri_idx.wrapping_add(corner));
            mat44_mul_3x3_vec3(&scalp_to_head, s.scalp_vertices.get(vertex))
        });

        // Set the position of the root
        let position = sp.u * v0 + sp.v * v1 + (1.0 - sp.u - sp.v) * v2 + scalp_to_head[3].xyz();

        // Get tangent vector
        let tangent = (v1 - v0).normalize();

        // Get normal of the triangle
        let normal = tangent.cross(v2 - v0).normalize();

        // Calculate basis for the triangle
        let binormal = tangent.cross(normal);
        let triangle_basis = quat_from_mat33(normal, binormal, tangent);

        // Calculate the new Bishop frame of the root
        let rotation = quat_mul_quat(triangle_basis, quat_decompress(sp.to_bishop));

        s.positions.set(strand_idx, HairPosition { position, rotation });

        // Calculate the transform that transforms the stored global pose to the space of the skinned root of the strand
        let initial_bishop = quat_decompress(s.initial_bishops.get(strand_idx));
        let rotation = quat_mul_quat(rotation, quat_conjugate(initial_bishop));
        let position = position - quat_mul_vec3(rotation, s.initial_positions.get(strand_idx));
        s.global_pose_transforms.set(strand_idx, HairGlobalPoseTransform { position, rotation });
    }
}
