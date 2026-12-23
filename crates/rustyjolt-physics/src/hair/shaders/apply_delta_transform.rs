// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::shaders::HairApplyDeltaTransform;
use crate::hair::shaders::common::{
    get_strand_material_index, get_vertex_strand_fraction, gradient_sampler_sample, is_vertex_fixed,
};
use crate::hair::structs::HairMaterial;
use rustyjolt_compute::cpu::Threads;
use rustyjolt_compute::hlsl::{Float4, mat44_mul_3x3_vec3, mat44_mul_3x4_vec3, quat_mul_quat};

pub(super) fn apply_delta_transform(s: &mut HairApplyDeltaTransform, threads: Threads) {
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
        let mut pos = s.positions.get(vtx);
        let mut vel = s.velocities.get(vtx);

        // Transform the position so that it stays in the same place in world space (if influence is 1)
        let influence = gradient_sampler_sample(material.world_transform_influence, strand_fraction);
        pos.position += influence * (mat44_mul_3x4_vec3(&context.delta_transform, pos.position) - pos.position);

        // Linear interpolate the rotation based on the influence
        let delta = influence * context.delta_transform_quat + Float4::new(0.0, 0.0, 0.0, 1.0 - influence);
        pos.rotation = quat_mul_quat(delta, pos.rotation).normalize();

        // Transform velocities
        vel.velocity = mat44_mul_3x3_vec3(&context.delta_transform, vel.velocity);
        vel.angular_velocity = mat44_mul_3x3_vec3(&context.delta_transform, vel.angular_velocity);

        // Write back vertex
        s.positions.set(vtx, pos);
        s.velocities.set(vtx, vel);
    }
}
