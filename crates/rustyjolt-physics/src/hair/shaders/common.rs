// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Functions of several shaders. C++: `HairCommon.h` and `HairApplyGlobalPose.h`.

use crate::hair::structs::{HairGlobalPoseTransform, HairMaterial, HairPosition, HairUpdateContext};
use rustyjolt_compute::View;
use rustyjolt_compute::hlsl::{Float3, Float4, UInt3, quat_mul_quat, quat_mul_vec3};
use rustyjolt_math::{std_max, std_min};

/// All materials, so that a dispatch reads each of them only once. A strand has one byte for its material.
pub(super) fn load_materials(materials: View<HairMaterial>) -> Vec<HairMaterial> {
    let mut materials: Vec<_> = materials.iter().take(256).collect();
    materials.resize(256, HairMaterial::default());
    materials
}

/// The grid has fixed point numbers while vertices are added. This converts to them.
pub const FLOAT_TO_FIXED: i32 = 1 << 10;
/// The inverse of [`FLOAT_TO_FIXED`].
pub const FIXED_TO_FLOAT: f32 = 1.0 / FLOAT_TO_FIXED as f32;

/// One bit per vertex.
pub fn is_vertex_fixed(vertices_fixed: View<u32>, vertex_index: u32) -> bool {
    (vertices_fixed.get(vertex_index >> 5) & (1 << (vertex_index & 31))) != 0
}

/// 0 or 1.
pub fn get_vertex_inv_mass(vertices_fixed: View<u32>, vertex_index: u32) -> f32 {
    if is_vertex_fixed(vertices_fixed, vertex_index) { 0.0 } else { 1.0 }
}

/// One byte per vertex: 0 at the root, 1 at the tip.
pub fn get_vertex_strand_fraction(strand_fractions: View<u32>, vertex_index: u32) -> f32 {
    let byte = (strand_fractions.get(vertex_index >> 2) >> ((vertex_index & 3) << 3)) & 0xff;
    byte as f32 * (1.0 / 255.0)
}

/// One byte per strand.
pub fn get_strand_vertex_count(strand_vertex_counts: View<u32>, strand_index: u32) -> u32 {
    (strand_vertex_counts.get(strand_index >> 2) >> ((strand_index & 3) << 3)) & 0xff
}

/// One byte per strand.
pub fn get_strand_material_index(strand_material_index: View<u32>, strand_index: u32) -> u32 {
    (strand_material_index.get(strand_index >> 2) >> ((strand_index & 3) << 3)) & 0xff
}

/// `GradientSampler::sample` for the shader.
pub fn gradient_sampler_sample(sampler: Float4, strand_fraction: f32) -> f32 {
    std_min(sampler.w, std_max(sampler.z, sampler.y + strand_fraction * sampler.x))
}

/// The cell of the grid in which `position` is, and where in the cell.
pub fn grid_position_to_index_and_fraction(context: &HairUpdateContext, position: Float3) -> (UInt3, Float3) {
    // Get position in grid space
    let grid_pos =
        ((position - context.grid_offset).max(Float3::default()) * context.grid_scale).min(context.grid_size_min1);
    let index = grid_pos.to_uint3().min(context.grid_size_min2);
    (index, grid_pos - index.to_float3())
}

/// The place of a cell in the buffer.
pub fn grid_index_to_buffer_index(context: &HairUpdateContext, index: UInt3) -> u32 {
    index
        .x
        .wrapping_add(index.y.wrapping_mul(context.grid_stride.y))
        .wrapping_add(index.z.wrapping_mul(context.grid_stride.z))
}

/// Moves a vertex towards the modeled pose, which can follow the scalp. C++: `ApplyGlobalPose`
pub fn apply_global_pose(
    pos: &mut HairPosition,
    rest_position: Float3,
    rest_orientation: Float4,
    global_pose_transform: &HairGlobalPoseTransform,
    material: &HairMaterial,
    strand_fraction: f32,
) {
    // LERP between stored global pose and global pose skinned to the scalp
    let skin_factor = gradient_sampler_sample(material.skin_global_pose, strand_fraction);
    let mut in_position = rest_position;
    in_position += skin_factor
        * (global_pose_transform.position + quat_mul_vec3(global_pose_transform.rotation, in_position) - in_position);
    let mut in_rotation = rest_orientation;
    in_rotation += skin_factor * (quat_mul_quat(global_pose_transform.rotation, in_rotation) - in_rotation);

    // LERP between simulated position and skinned position
    let pose_factor = gradient_sampler_sample(material.global_pose, strand_fraction);
    pos.position += pose_factor * (in_position - pos.position);
    pos.rotation += pose_factor * (in_rotation - pos.rotation);
    pos.rotation = pos.rotation.normalize();
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustyjolt_testkit::{Golden, In, Out};

    fn v3(i: &mut In) -> Float3 {
        let [x, y, z] = i.f32s();
        Float3::new(x, y, z)
    }

    fn v4(i: &mut In) -> Float4 {
        let [x, y, z, w] = i.f32s();
        Float4::new(x, y, z, w)
    }

    fn u3(i: &mut In) -> UInt3 {
        let [x, y, z] = i.u32s();
        UInt3::new(x, y, z)
    }

    fn put_u3(o: &mut Out, v: UInt3) {
        o.u32s(&[v.x, v.y, v.z]);
    }

    fn put_position(o: &mut Out, v: HairPosition) {
        o.f32s(&[v.position.x, v.position.y, v.position.z]);
        o.f32s(&[v.rotation.x, v.rotation.y, v.rotation.z, v.rotation.w]);
    }

    /// See `oracle/src/PhysHairShadersCommon.cpp`.
    #[test]
    fn golden_common() {
        let golden = Golden::load("phys.hair_shaders_common");
        golden.check("bits", |i, o| {
            let words: [u32; 4] = i.u32s();
            let view = View::new(&words);
            for _ in 0..8 {
                let (vertex, strand) = (i.u32(), i.u32());
                o.bool(is_vertex_fixed(view, vertex));
                o.f32(get_vertex_inv_mass(view, vertex));
                o.f32(get_vertex_strand_fraction(view, strand));
                o.u32(get_strand_vertex_count(view, strand));
                o.u32(get_strand_material_index(view, strand));
            }
        });
        golden.check("gradient_sampler_sample", |i, o| {
            for _ in 0..8 {
                let (sampler, fraction) = (v4(i), i.f32());
                o.f32(gradient_sampler_sample(sampler, fraction));
            }
        });
        golden.check("grid", |i, o| {
            for _ in 0..8 {
                let context = HairUpdateContext {
                    grid_offset: v3(i),
                    grid_scale: v3(i),
                    grid_size_min1: v3(i),
                    grid_size_min2: u3(i),
                    grid_stride: u3(i),
                    ..Default::default()
                };
                let (index, fraction) = grid_position_to_index_and_fraction(&context, v3(i));
                put_u3(o, index);
                o.f32s(&[fraction.x, fraction.y, fraction.z]);
                o.u32(grid_index_to_buffer_index(&context, index));
                o.u32(grid_index_to_buffer_index(&context, u3(i)));
            }
        });
        golden.check("apply_global_pose", |i, o| {
            for _ in 0..4 {
                let mut pos = HairPosition { position: v3(i), rotation: v4(i) };
                let (rest_position, rest_orientation) = (v3(i), v4(i));
                let transform = HairGlobalPoseTransform { position: v3(i), rotation: v4(i) };
                let material = HairMaterial { skin_global_pose: v4(i), global_pose: v4(i), ..Default::default() };
                apply_global_pose(&mut pos, rest_position, rest_orientation, &transform, &material, i.f32());
                put_position(o, pos);
            }
        });
    }
}
