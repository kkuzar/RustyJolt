// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Functions of several shaders. C++: `HairCommon.h` and `HairApplyGlobalPose.h`.

#![expect(unused_variables)]

use crate::hair::structs::{HairGlobalPoseTransform, HairMaterial, HairPosition, HairUpdateContext};
use rustyjolt_compute::View;
use rustyjolt_compute::hlsl::{Float3, Float4, UInt3};

/// The grid has fixed point numbers while vertices are added. This converts to them.
pub const FLOAT_TO_FIXED: i32 = 1 << 10;
/// The inverse of [`FLOAT_TO_FIXED`].
pub const FIXED_TO_FLOAT: f32 = 1.0 / FLOAT_TO_FIXED as f32;

/// One bit per vertex.
pub fn is_vertex_fixed(vertices_fixed: View<u32>, vertex_index: u32) -> bool {
    todo!()
}

/// 0 or 1.
pub fn get_vertex_inv_mass(vertices_fixed: View<u32>, vertex_index: u32) -> f32 {
    todo!()
}

/// One byte per vertex: 0 at the root, 1 at the tip.
pub fn get_vertex_strand_fraction(strand_fractions: View<u32>, vertex_index: u32) -> f32 {
    todo!()
}

/// One byte per strand.
pub fn get_strand_vertex_count(strand_vertex_counts: View<u32>, strand_index: u32) -> u32 {
    todo!()
}

/// One byte per strand.
pub fn get_strand_material_index(strand_material_index: View<u32>, strand_index: u32) -> u32 {
    todo!()
}

/// `GradientSampler::sample` for the shader.
pub fn gradient_sampler_sample(sampler: Float4, strand_fraction: f32) -> f32 {
    todo!()
}

/// The cell of the grid in which `position` is, and where in the cell.
pub fn grid_position_to_index_and_fraction(context: &HairUpdateContext, position: Float3) -> (UInt3, Float3) {
    todo!()
}

/// The place of a cell in the buffer.
pub fn grid_index_to_buffer_index(context: &HairUpdateContext, index: UInt3) -> u32 {
    todo!()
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
    todo!()
}
