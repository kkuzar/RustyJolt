// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The structs that the shaders and the CPU share. C++: `HairStructs.h`, with `JPH_` in front of the names.

use rustyjolt_compute::hlsl::{Float3, Float4, Mat44, UInt3};
use rustyjolt_compute::shader_struct;

/// The group size of the shaders that run for each simulated vertex.
pub const HAIR_PER_VERTEX_BATCH: u32 = 64;
/// The group size of the shaders that run for each cell of the grid.
pub const HAIR_PER_GRID_CELL_BATCH: u32 = 32;
/// The group size of the shaders that run for each simulated strand.
pub const HAIR_PER_STRAND_BATCH: u32 = 32;
/// The group size of the shader that runs for each render vertex.
pub const HAIR_PER_RENDER_VERTEX_BATCH: u32 = 128;

/// The number of simulated vertices that move a render vertex. C++: `cHairNumSVertexInfluences`
pub const HAIR_NUM_SVERTEX_INFLUENCES: usize = 3;

shader_struct! {
    /// How much a joint moves a vertex of the scalp.
    pub struct HairSkinWeight {
        /// The index in the joint matrices.
        pub joint_idx: u32,
        /// All weights of a vertex together are 1.
        pub weight: f32,
    }

    /// Where a strand is attached to the scalp.
    pub struct HairSkinPoint {
        /// The index in `scalp_triangles`.
        pub triangle_index: u32,
        /// Barycentric coordinate of the first vertex.
        pub u: f32,
        /// Barycentric coordinate of the second vertex.
        pub v: f32,
        /// Rotates the frame of the triangle (normal and first edge) to the Bishop frame of the root. Compressed.
        pub to_bishop: u32,
    }

    /// How the scalp has moved a strand from the modeled pose.
    #[allow(missing_docs)]
    pub struct HairGlobalPoseTransform {
        pub position: Float3,
        pub rotation: Float4,
    }

    /// How a simulated vertex moves a render vertex.
    pub struct HairSVertexInfluence {
        /// The index in the buffer of positions.
        pub vertex_index: u32,
        /// The render vertex in the frame of the simulated vertex.
        pub relative_position: Float3,
        /// 0 = not attached, 1 = fully attached.
        pub weight: f32,
    }

    /// A simulated vertex, and the rotation of the rod from it to the next vertex.
    #[allow(missing_docs)]
    pub struct HairPosition {
        pub position: Float3,
        pub rotation: Float4,
    }

    /// The velocities of a simulated vertex.
    #[allow(missing_docs)]
    pub struct HairVelocity {
        pub velocity: Float3,
        pub angular_velocity: Float3,
    }

    /// A [`Material`](crate::hair::Material) with the values for one iteration. The `Float4` are
    /// [`GradientSampler`](crate::hair::GradientSampler)s, except `bend_compliance_multiplier`.
    #[allow(missing_docs)]
    pub struct HairMaterial {
        pub world_transform_influence: Float4,
        pub global_pose: Float4,
        pub skin_global_pose: Float4,
        pub gravity_factor: Float4,
        pub hair_radius: Float4,
        pub bend_compliance_multiplier: Float4,
        pub grid_velocity_factor: Float4,
        pub enable_collision: u32,
        pub enable_lra: u32,
        pub enable_grid: u32,
        pub friction: f32,
        pub exp_linear_damping_delta_time: f32,
        pub exp_angular_damping_delta_time: f32,
        pub bend_compliance_inv_delta_time_sq: f32,
        pub stretch_compliance_inv_delta_time_sq: f32,
        pub grid_density_force_factor: f32,
        pub inertia_multiplier: f32,
        pub max_linear_velocity_sq: f32,
        pub max_angular_velocity_sq: f32,
    }

    /// The closest plane of the hulls near a simulated vertex.
    #[allow(missing_docs)]
    pub struct HairCollisionPlane {
        pub plane: Float4,
        pub shape_index: u32,
    }

    /// The movement of a hull, in the space of the hair.
    #[allow(missing_docs)]
    pub struct HairCollisionShape {
        pub center_of_mass: Float3,
        pub linear_velocity: Float3,
        pub angular_velocity: Float3,
    }

    /// The constants of all shaders in an update: `gContext`.
    #[allow(missing_docs)]
    pub struct HairUpdateContext {
        pub num_strands: u32,
        pub num_vertices: u32,
        pub num_grid_points: u32,
        pub num_render_vertices: u32,
        pub grid_size_min2: UInt3,
        pub two_div_delta_time: f32,
        pub grid_size_min1: Float3,
        pub delta_time: f32,
        pub grid_offset: Float3,
        pub half_delta_time: f32,
        pub grid_scale: Float3,
        pub inv_delta_time_sq: f32,
        pub sub_step_gravity: Float3,
        pub num_skin_vertices: u32,
        pub grid_stride: UInt3,
        pub num_skin_weights_per_vertex: u32,
        pub delta_transform: Mat44,
        pub scalp_to_head: Mat44,
        pub delta_transform_quat: Float4,
    }

    /// The constants of an iteration: `gIterationContext`.
    pub struct HairIterationContext {
        /// The number of the iteration, from 1, times the time step.
        pub accumulated_delta_time: f32,
        /// The part of the way from the current to the target position of the roots that this iteration goes.
        pub iteration_fraction: f32,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hair::shaders::tests::{jolt_source, plain};
    use rustyjolt_compute::ShaderType;
    use std::fmt::Debug;

    /// The names of the members and the number of words, as in `HairStructs.h`.
    fn check<T: ShaderType + Debug>(cpp_name: &str) {
        let source = jolt_source("HairStructs.h");
        let (_, body) = source.split_once(&format!("_BEGIN({cpp_name}")).unwrap();
        let (body, _) = body.split_once(&format!("_END({cpp_name})")).unwrap();
        let mut words = 0;
        let mut names = Vec::new();
        for line in body.lines().filter(|line| line.contains("_MEMBER(")) {
            let (_, member) = line.split_once("_MEMBER(JPH_").unwrap();
            let (cpp_type, name) = member.split_once(')').unwrap().0.split_once(',').unwrap();
            words += match cpp_type {
                "float" | "uint" => 1,
                "float3" | "uint3" => 3,
                "float4" | "Quat" | "Plane" => 4,
                "Mat44" => 16,
                _ => panic!("{cpp_type}"),
            };
            names.push(plain(name));
        }
        // The lines with one level of indentation are the members
        let text = format!("{:#?}", T::default());
        let members = text
            .lines()
            .filter_map(|line| line.strip_prefix("    "))
            .filter(|line| line.starts_with(|c: char| c.is_ascii_lowercase()));
        assert_eq!(members.map(|line| plain(line.split(':').next().unwrap())).collect::<Vec<_>>(), names, "{cpp_name}");
        assert_eq!(T::WORDS, words, "{cpp_name}");
    }

    #[test]
    fn same_members_as_cpp() {
        check::<HairSkinWeight>("JPH_HairSkinWeight");
        check::<HairSkinPoint>("JPH_HairSkinPoint");
        check::<HairGlobalPoseTransform>("JPH_HairGlobalPoseTransform");
        check::<HairSVertexInfluence>("JPH_HairSVertexInfluence");
        check::<HairPosition>("JPH_HairPosition");
        check::<HairVelocity>("JPH_HairVelocity");
        check::<HairMaterial>("JPH_HairMaterial");
        check::<HairCollisionPlane>("JPH_HairCollisionPlane");
        check::<HairCollisionShape>("JPH_HairCollisionShape");
        check::<HairUpdateContext>("JPH_HairUpdateContext");
        check::<HairIterationContext>("JPH_HairIterationContext");
        const { assert!(HairUpdateContext::FITS_CONSTANT_BUFFER && HairIterationContext::FITS_CONSTANT_BUFFER) };
    }
}
