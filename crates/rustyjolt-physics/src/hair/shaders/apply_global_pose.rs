// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::shaders::HairApplyGlobalPose;
use crate::hair::shaders::common::{self, get_strand_material_index, get_vertex_strand_fraction, is_vertex_fixed};
use crate::hair::structs::{HairMaterial, HairPosition};
use rustyjolt_compute::cpu::Threads;
use rustyjolt_compute::hlsl::quat_decompress;

pub(super) fn apply_global_pose(s: &mut HairApplyGlobalPose, threads: Threads) {
    let materials: Vec<HairMaterial> = s.materials.iter().collect();
    let context = s.context;
    for tid in threads.x() {
        let vtx = tid.wrapping_add(context.num_strands); // Skip the root of each strand, it's fixed
        if vtx >= context.num_vertices || is_vertex_fixed(s.vertices_fixed, vtx) {
            continue;
        }

        // Load the material
        let strand_idx = vtx.checked_rem(context.num_strands).unwrap_or_default();
        let material_idx = get_strand_material_index(s.strand_material_index, strand_idx);
        let material = materials.get(material_idx as usize).copied().unwrap_or_default();

        // Load the vertex
        let strand_fraction = get_vertex_strand_fraction(s.strand_fractions, vtx);
        let initial_pos = s.initial_positions.get(vtx);
        let initial_bishop = quat_decompress(s.initial_bishops.get(vtx));
        let global_pose_transform = s.global_pose_transforms.get(strand_idx);

        // Only apply global pose
        let mut pos = HairPosition::default();
        common::apply_global_pose(
            &mut pos,
            initial_pos,
            initial_bishop,
            &global_pose_transform,
            &material,
            strand_fraction,
        );

        // Write back vertex
        s.positions.set(vtx, pos);
    }
}
