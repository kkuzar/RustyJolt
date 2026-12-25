// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The shaders of hair for the CPU. The buffers have the names and the order of `third_party/JoltPhysics/Jolt/Shaders/Hair*Bindings.h`.
//!
//! An application can replace a shader: register its own one with the same name and buffers.

mod apply_delta_transform;
mod apply_global_pose;
mod calculate_collision_planes;
mod calculate_render_positions;
mod common;
mod grid;
mod integrate;
mod skin_roots;
mod skin_vertices;
mod teleport;
mod update_roots;
mod update_strands;
mod update_velocity;

use crate::hair::structs::*;
use rustyjolt_compute::cpu::{ComputeSystemCPU, CpuShader};
use rustyjolt_compute::hlsl::{Float3, Float4, Int4, Mat44};
use rustyjolt_compute::{ComputeError, ComputeShader, ComputeSystem, cpu_shader};
use std::sync::Arc;

cpu_shader! {
    /// Puts all vertices in the modeled pose, without velocity.
    pub struct HairTeleport = "HairTeleport" [HAIR_PER_VERTEX_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
    }
    buffer {
        initial_positions = "gInitialPositions": Float3,
        initial_bishops = "gInitialBishops": u32,
    }
    rw {
        positions = "gPositions": HairPosition,
        velocities = "gVelocities": HairVelocity,
    }
    main = teleport::teleport;

    /// Moves the vertices to the new space of the hair.
    pub struct HairApplyDeltaTransform = "HairApplyDeltaTransform" [HAIR_PER_VERTEX_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
    }
    buffer {
        vertices_fixed = "gVerticesFixed": u32,
        strand_fractions = "gStrandFractions": u32,
        strand_material_index = "gStrandMaterialIndex": u32,
        materials = "gMaterials": HairMaterial,
    }
    rw {
        positions = "gPositions": HairPosition,
        velocities = "gVelocities": HairVelocity,
    }
    main = apply_delta_transform::apply_delta_transform;

    /// Moves the vertices of the scalp with the joints.
    pub struct HairSkinVertices = "HairSkinVertices" [HAIR_PER_VERTEX_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
    }
    buffer {
        scalp_vertices = "gScalpVertices": Float3,
        scalp_skin_weights = "gScalpSkinWeights": HairSkinWeight,
        scalp_joint_matrices = "gScalpJointMatrices": Mat44,
    }
    rw {
        scalp_vertices_out = "gScalpVerticesOut": Float3,
    }
    main = skin_vertices::skin_vertices;

    /// Moves the roots of the strands with the scalp.
    pub struct HairSkinRoots = "HairSkinRoots" [HAIR_PER_STRAND_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
    }
    buffer {
        skin_points = "gSkinPoints": HairSkinPoint,
        scalp_vertices = "gScalpVertices": Float3,
        scalp_triangles = "gScalpTriangles": u32,
        initial_positions = "gInitialPositions": Float3,
        initial_bishops = "gInitialBishops": u32,
    }
    rw {
        positions = "gPositions": HairPosition,
        global_pose_transforms = "gGlobalPoseTransforms": HairGlobalPoseTransform,
    }
    main = skin_roots::skin_roots;

    /// Moves the vertices towards the modeled pose, when nothing else is simulated.
    pub struct HairApplyGlobalPose = "HairApplyGlobalPose" [HAIR_PER_VERTEX_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
    }
    buffer {
        vertices_fixed = "gVerticesFixed": u32,
        strand_fractions = "gStrandFractions": u32,
        initial_positions = "gInitialPositions": Float3,
        initial_bishops = "gInitialBishops": u32,
        strand_material_index = "gStrandMaterialIndex": u32,
        materials = "gMaterials": HairMaterial,
        global_pose_transforms = "gGlobalPoseTransforms": HairGlobalPoseTransform,
    }
    rw {
        positions = "gPositions": HairPosition,
    }
    main = apply_global_pose::apply_global_pose;

    /// Finds the closest plane of the hulls for each vertex.
    pub struct HairCalculateCollisionPlanes = "HairCalculateCollisionPlanes" [HAIR_PER_VERTEX_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
    }
    buffer {
        positions = "gPositions": HairPosition,
        shape_planes = "gShapePlanes": Float4,
        shape_vertices = "gShapeVertices": Float3,
        shape_indices = "gShapeIndices": u32,
    }
    rw {
        collision_planes = "gCollisionPlanes": HairCollisionPlane,
    }
    main = calculate_collision_planes::calculate_collision_planes;

    /// Sets the grid to zero.
    pub struct HairGridClear = "HairGridClear" [HAIR_PER_GRID_CELL_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
    }
    buffer {}
    rw {
        velocity_and_density = "gVelocityAndDensity": Int4,
    }
    main = grid::clear;

    /// Adds the velocity and the mass of each vertex to the grid, as fixed point numbers.
    pub struct HairGridAccumulate = "HairGridAccumulate" [HAIR_PER_VERTEX_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
    }
    buffer {
        vertices_fixed = "gVerticesFixed": u32,
        positions = "gPositions": HairPosition,
        velocities = "gVelocities": HairVelocity,
    }
    rw {
        velocity_and_density = "gVelocityAndDensity": i32,
    }
    main = grid::accumulate;

    /// Divides the velocities by the mass and converts the grid to `Float4`.
    pub struct HairGridNormalize = "HairGridNormalize" [HAIR_PER_GRID_CELL_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
    }
    buffer {}
    rw {
        velocity_and_density = "gVelocityAndDensity": Int4,
    }
    main = grid::normalize;

    /// Applies the grid, gravity and damping, and moves the vertices. For the first iteration.
    pub struct HairIntegrate = "HairIntegrate" [HAIR_PER_VERTEX_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
    }
    buffer {
        vertices_fixed = "gVerticesFixed": u32,
        strand_fractions = "gStrandFractions": u32,
        neutral_density = "gNeutralDensity": f32,
        velocity_and_density = "gVelocityAndDensity": Float4,
        strand_material_index = "gStrandMaterialIndex": u32,
        materials = "gMaterials": HairMaterial,
        velocities = "gVelocities": HairVelocity,
    }
    rw {
        positions = "gPositions": HairPosition,
        previous_positions = "gPreviousPositions": HairPosition,
    }
    main = integrate::integrate;

    /// Moves the roots a part of the way to their target.
    pub struct HairUpdateRoots = "HairUpdateRoots" [HAIR_PER_STRAND_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
        iteration_context = "gIterationContext": HairIterationContext,
    }
    buffer {
        target_positions = "gTargetPositions": HairPosition,
        target_global_pose_transforms = "gTargetGlobalPoseTransforms": HairGlobalPoseTransform,
    }
    rw {
        positions = "gPositions": HairPosition,
        global_pose_transforms = "gGlobalPoseTransforms": HairGlobalPoseTransform,
    }
    main = update_roots::update_roots;

    /// Solves the constraints along each strand.
    pub struct HairUpdateStrands = "HairUpdateStrands" [HAIR_PER_STRAND_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
    }
    buffer {
        vertices_fixed = "gVerticesFixed": u32,
        strand_fractions = "gStrandFractions": u32,
        initial_positions = "gInitialPositions": Float3,
        omega0s = "gOmega0s": u32,
        initial_lengths = "gInitialLengths": f32,
        strand_vertex_counts = "gStrandVertexCounts": u32,
        strand_material_index = "gStrandMaterialIndex": u32,
        materials = "gMaterials": HairMaterial,
    }
    rw {
        positions = "gPositions": HairPosition,
    }
    main = update_strands::update_strands;

    /// Collides, and calculates the velocities. For the last iteration.
    pub struct HairUpdateVelocity = "HairUpdateVelocity" [HAIR_PER_VERTEX_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
        iteration_context = "gIterationContext": HairIterationContext,
    }
    buffer {
        vertices_fixed = "gVerticesFixed": u32,
        strand_fractions = "gStrandFractions": u32,
        initial_positions = "gInitialPositions": Float3,
        initial_bishops = "gInitialBishops": u32,
        strand_material_index = "gStrandMaterialIndex": u32,
        materials = "gMaterials": HairMaterial,
        previous_positions = "gPreviousPositions": HairPosition,
        global_pose_transforms = "gGlobalPoseTransforms": HairGlobalPoseTransform,
        collision_shapes = "gCollisionShapes": HairCollisionShape,
        collision_planes = "gCollisionPlanes": HairCollisionPlane,
    }
    rw {
        positions = "gPositions": HairPosition,
        velocities = "gVelocities": HairVelocity,
    }
    main = update_velocity::update_velocity;

    /// `HairUpdateVelocity` and then `HairIntegrate` for the next iteration.
    pub struct HairUpdateVelocityIntegrate = "HairUpdateVelocityIntegrate" [HAIR_PER_VERTEX_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
        iteration_context = "gIterationContext": HairIterationContext,
    }
    buffer {
        vertices_fixed = "gVerticesFixed": u32,
        strand_fractions = "gStrandFractions": u32,
        initial_positions = "gInitialPositions": Float3,
        initial_bishops = "gInitialBishops": u32,
        neutral_density = "gNeutralDensity": f32,
        velocity_and_density = "gVelocityAndDensity": Float4,
        strand_material_index = "gStrandMaterialIndex": u32,
        materials = "gMaterials": HairMaterial,
        global_pose_transforms = "gGlobalPoseTransforms": HairGlobalPoseTransform,
        collision_shapes = "gCollisionShapes": HairCollisionShape,
        collision_planes = "gCollisionPlanes": HairCollisionPlane,
    }
    rw {
        previous_positions = "gPreviousPositions": HairPosition,
        positions = "gPositions": HairPosition,
    }
    main = update_velocity::update_velocity_integrate;

    /// Calculates the render vertices from the simulated vertices.
    pub struct HairCalculateRenderPositions = "HairCalculateRenderPositions" [HAIR_PER_RENDER_VERTEX_BATCH, 1, 1];
    constant {
        context = "gContext": HairUpdateContext,
    }
    buffer {
        svertex_influences = "gSVertexInfluences": HairSVertexInfluence,
        positions = "gPositions": HairPosition,
    }
    rw {
        render_positions = "gRenderPositions": Float3,
    }
    main = calculate_render_positions::calculate_render_positions;
}

/// The shaders that all hairs share.
#[allow(missing_docs)]
pub struct HairShaders {
    pub teleport: Arc<dyn ComputeShader>,
    pub apply_delta_transform: Arc<dyn ComputeShader>,
    pub skin_vertices: Arc<dyn ComputeShader>,
    pub skin_roots: Arc<dyn ComputeShader>,
    pub apply_global_pose: Arc<dyn ComputeShader>,
    pub calculate_collision_planes: Arc<dyn ComputeShader>,
    pub grid_clear: Arc<dyn ComputeShader>,
    pub grid_accumulate: Arc<dyn ComputeShader>,
    pub grid_normalize: Arc<dyn ComputeShader>,
    pub integrate: Arc<dyn ComputeShader>,
    pub update_roots: Arc<dyn ComputeShader>,
    pub update_strands: Arc<dyn ComputeShader>,
    pub update_velocity: Arc<dyn ComputeShader>,
    pub update_velocity_integrate: Arc<dyn ComputeShader>,
    pub calculate_render_positions: Arc<dyn ComputeShader>,
}

impl HairShaders {
    /// Loads all shaders. For the CPU call [`hair_register_shaders`] before. In C++ `Init`, and `AllValid` shows errors.
    pub fn new(system: &dyn ComputeSystem) -> Result<Self, ComputeError> {
        let load = |shader: CpuShader| system.create_compute_shader(shader.name, shader.group_size);
        Ok(Self {
            teleport: load(HairTeleport::SHADER)?,
            apply_delta_transform: load(HairApplyDeltaTransform::SHADER)?,
            skin_vertices: load(HairSkinVertices::SHADER)?,
            skin_roots: load(HairSkinRoots::SHADER)?,
            apply_global_pose: load(HairApplyGlobalPose::SHADER)?,
            calculate_collision_planes: load(HairCalculateCollisionPlanes::SHADER)?,
            grid_clear: load(HairGridClear::SHADER)?,
            grid_accumulate: load(HairGridAccumulate::SHADER)?,
            grid_normalize: load(HairGridNormalize::SHADER)?,
            integrate: load(HairIntegrate::SHADER)?,
            update_roots: load(HairUpdateRoots::SHADER)?,
            update_strands: load(HairUpdateStrands::SHADER)?,
            update_velocity: load(HairUpdateVelocity::SHADER)?,
            update_velocity_integrate: load(HairUpdateVelocityIntegrate::SHADER)?,
            calculate_render_positions: load(HairCalculateRenderPositions::SHADER)?,
        })
    }
}

/// All shaders of hair.
pub const HAIR_SHADERS: [CpuShader; 15] = [
    HairTeleport::SHADER,
    HairApplyDeltaTransform::SHADER,
    HairSkinVertices::SHADER,
    HairSkinRoots::SHADER,
    HairApplyGlobalPose::SHADER,
    HairCalculateCollisionPlanes::SHADER,
    HairGridClear::SHADER,
    HairGridAccumulate::SHADER,
    HairGridNormalize::SHADER,
    HairIntegrate::SHADER,
    HairUpdateRoots::SHADER,
    HairUpdateStrands::SHADER,
    HairUpdateVelocity::SHADER,
    HairUpdateVelocityIntegrate::SHADER,
    HairCalculateRenderPositions::SHADER,
];

/// Makes the shaders of hair known to the CPU backend.
/// C++: `RegisterHair`.
pub fn hair_register_shaders(system: &mut ComputeSystemCPU) {
    HAIR_SHADERS.into_iter().for_each(|shader| system.register_shader(shader));
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use rustyjolt_compute::cpu::EBindingType;
    use rustyjolt_compute::{ComputeBuffer, ComputeQueue, EBufferType};
    use std::sync::Mutex;

    /// A file of the C++ shaders.
    pub fn jolt_source(name: &str) -> String {
        std::fs::read_to_string(format!(
            "{}/../../third_party/JoltPhysics/Jolt/Shaders/{name}",
            env!("CARGO_MANIFEST_DIR")
        ))
        .unwrap()
    }

    /// A name without the differences between C++ and Rust.
    pub fn plain(name: &str) -> String {
        name.trim().replace('_', "").to_lowercase()
    }

    #[test]
    fn same_buffers_as_cpp() {
        for shader in HAIR_SHADERS {
            let mut cpp = Vec::new();
            for line in jolt_source(&format!("{}Bindings.h", shader.name)).lines().filter(|line| line.starts_with('\t'))
            {
                let Some((_, line)) = line.split_once("JPH_SHADER_BIND_").filter(|_| !line.contains("#define")) else {
                    continue;
                };
                let (kind, arguments) = line.split_once(')').unwrap().0.split_once('(').unwrap();
                let binding_type = match kind {
                    "RW_BUFFER" | "RENDER_POSITIONS" => EBindingType::RWBuffer,
                    _ => EBindingType::Buffer,
                };
                cpp.push((arguments.split(", ").last().unwrap().to_owned(), binding_type));
            }
            let is_constant = |binding_type| binding_type == EBindingType::ConstantBuffer;
            let rust = shader.bindings.iter().filter(|b| !is_constant(b.binding_type));
            assert_eq!(rust.map(|b| (b.name.to_owned(), b.binding_type)).collect::<Vec<_>>(), cpp, "{}", shader.name);

            let source = jolt_source(&format!("{}.hlsl", shader.name));
            let uses = |constant: &str| {
                let headers =
                    source.lines().filter_map(|l| l.strip_prefix("#include \"")?.split('"').next()).map(jolt_source);
                std::iter::once(source.clone()).chain(headers).any(|text| text.contains(constant))
            };
            let mut constants = vec!["gContext"];
            if uses("cAccumulatedDeltaTime") || uses("cIterationFraction") {
                constants.push("gIterationContext");
            }
            let rust = shader.bindings.iter().filter(|b| is_constant(b.binding_type));
            assert_eq!(rust.map(|b| b.name).collect::<Vec<_>>(), constants, "{}", shader.name);

            let group = match shader.group_size {
                [HAIR_PER_VERTEX_BATCH, 1, 1] => "cHairPerVertexBatch",
                [HAIR_PER_RENDER_VERTEX_BATCH, 1, 1] => "cHairPerRenderVertexBatch",
                [HAIR_PER_STRAND_BATCH, 1, 1] if source.contains("cHairPerStrandBatch") => "cHairPerStrandBatch",
                _ => "cHairPerGridCellBatch",
            };
            assert!(source.contains(&format!("main, {group}, 1, 1)")), "{}", shader.name);
        }
    }

    #[derive(Default)]
    struct System(Mutex<Vec<(String, [u32; 3])>>, bool);

    struct Shader([u32; 3]);

    impl ComputeShader for Shader {
        fn get_group_size(&self) -> [u32; 3] {
            self.0
        }
    }

    impl ComputeSystem for System {
        fn create_compute_shader(&self, name: &str, size: [u32; 3]) -> Result<Arc<dyn ComputeShader>, ComputeError> {
            if self.1 {
                return Err(ComputeError::Shader(name.into()));
            }
            self.0.lock().unwrap().push((name.into(), size));
            Ok(Arc::new(Shader(size)))
        }

        fn create_compute_buffer(
            &self,
            _: EBufferType,
            _: usize,
            _: usize,
            _: Option<&[u32]>,
        ) -> Result<Arc<dyn ComputeBuffer>, ComputeError> {
            unreachable!()
        }

        fn create_compute_queue(&self) -> Result<Box<dyn ComputeQueue>, ComputeError> {
            unreachable!()
        }
    }

    #[test]
    fn loads_each_shader_once() {
        let system = System::default();
        let shaders = HairShaders::new(&system).unwrap();
        let loaded = system.0.into_inner().unwrap();
        assert_eq!(loaded, HAIR_SHADERS.map(|shader| (shader.name.to_owned(), shader.group_size)));
        assert_eq!(shaders.calculate_render_positions.get_group_size(), [HAIR_PER_RENDER_VERTEX_BATCH, 1, 1]);
        assert!(HairShaders::new(&System(Mutex::default(), true)).is_err());
    }
}
