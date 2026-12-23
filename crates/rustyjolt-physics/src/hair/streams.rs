// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::{
    Gradient, HairError, HairSettings, HairSkinPoint, HairSkinWeight, Material, RStrand, RVertex, SStrand, SVertex,
    SVertexInfluence,
};
use rustyjolt_geometry::IndexedTriangleNoMaterial;
use rustyjolt_math::{Float4, Vec3};
use rustyjolt_stream::{BinaryState, StreamIn, binary_state, rtti};
use std::io::{Error, ErrorKind, Result, Write};

rtti!(HairSkinWeight, "HairSettings::SkinWeight" { "mJointIdx": joint_idx, "mWeight": weight });
rtti!(HairSkinPoint, "HairSettings::SkinPoint" { "mTriangleIndex": triangle_index, "mU": u, "mV": v });
rtti!(SVertexInfluence, "HairSettings::SVertexInfluence" {
    "mVertexIndex": vertex_index, "mRelativePosition": relative_position, "mWeight": weight,
});
rtti!(RVertex, "HairSettings::RVertex" { "mPosition": position, "mInfluences": influences });
rtti!(SVertex, "HairSettings::SVertex" { "mPosition": position, "mInvMass": inv_mass });
rtti!(RStrand, "HairSettings::RStrand" { "mStartVtx": start_vtx, "mEndVtx": end_vtx });
rtti!(SStrand, "HairSettings::SStrand" {
    "mStartVtx": start_vtx, "mEndVtx": end_vtx, "mMaterialIndex": material_index,
});
rtti!(Gradient, "HairSettings::Gradient" {
    "mMin": min, "mMax": max, "mMinFraction": min_fraction, "mMaxFraction": max_fraction,
});
rtti!(Material, "HairSettings::Material" {
    "mEnableCollision": enable_collision,
    "mEnableLRA": enable_lra,
    "mLinearDamping": linear_damping,
    "mAngularDamping": angular_damping,
    "mMaxLinearVelocity": max_linear_velocity,
    "mMaxAngularVelocity": max_angular_velocity,
    "mGravityFactor": gravity_factor,
    "mFriction": friction,
    "mBendCompliance": bend_compliance,
    "mBendComplianceMultiplier": bend_compliance_multiplier,
    "mStretchCompliance": stretch_compliance,
    "mInertiaMultiplier": inertia_multiplier,
    "mHairRadius": hair_radius,
    "mWorldTransformInfluence": world_transform_influence,
    "mGridVelocityFactor": grid_velocity_factor,
    "mGridDensityForceFactor": grid_density_force_factor,
    "mGlobalPose": global_pose,
    "mSkinGlobalPose": skin_global_pose,
    "mSimulationStrandsFraction": simulation_strands_fraction,
    "mGravityPreloadFactor": gravity_preload_factor,
});
rtti!(HairSettings, "HairSettings" {
    "mSimVertices": sim_vertices,
    "mSimStrands": sim_strands,
    "mRenderVertices": render_vertices,
    "mRenderStrands": render_strands,
    "mScalpVertices": scalp_vertices,
    "mScalpTriangles": scalp_triangles,
    "mScalpInverseBindPose": scalp_inverse_bind_pose,
    "mScalpSkinWeights": scalp_skin_weights,
    "mScalpNumSkinWeightsPerVertex": scalp_num_skin_weights_per_vertex,
    "mNumIterationsPerSecond": num_iterations_per_second,
    "mMaxDeltaTime": max_delta_time,
    "mGridSize": grid_size,
    "mSimulationBoundsPadding": simulation_bounds_padding,
    "mInitialGravity": initial_gravity,
    "mMaterials": materials,
});

// C++ writes these lists as they are in memory. They have no padding
binary_state!(HairSkinWeight { joint_idx, weight });
binary_state!(HairSkinPoint { triangle_index, u, v, to_bishop });
binary_state!(SVertexInfluence { vertex_index, relative_position, weight });
binary_state!(RVertex { position, influences });
binary_state!(SVertex { position, inv_mass, length, strand_fraction, bishop, omega0 });
binary_state!(RStrand { start_vtx, end_vtx });
binary_state!(SStrand { start_vtx, end_vtx, material_index });
binary_state!(Gradient { min, max, min_fraction, max_fraction });
binary_state!(Material {
    enable_collision,
    enable_lra,
    linear_damping,
    angular_damping,
    max_linear_velocity,
    max_angular_velocity,
    gravity_factor,
    friction,
    bend_compliance,
    bend_compliance_multiplier,
    stretch_compliance,
    inertia_multiplier,
    hair_radius,
    world_transform_influence,
    grid_velocity_factor,
    grid_density_force_factor,
    global_pose,
    skin_global_pose,
    simulation_strands_fraction,
    gravity_preload_factor,
});

/// With all members that `init` has calculated. When there are such members, both functions call
/// [`HairSettings::validate`] and return `InvalidData` when it fails, so that all that was saved can be restored.
impl BinaryState for HairSettings {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.validate_stream()?;
        self.sim_vertices.save_binary_state(stream)?;
        self.sim_strands.save_binary_state(stream)?;
        self.render_vertices.save_binary_state(stream)?;
        self.render_strands.save_binary_state(stream)?;
        self.scalp_vertices.save_binary_state(stream)?;
        let triangles: Vec<[u32; 3]> = self.scalp_triangles.iter().map(|t| t.idx).collect();
        triangles.save_binary_state(stream)?;
        self.scalp_inverse_bind_pose.save_binary_state(stream)?;
        self.scalp_skin_weights.save_binary_state(stream)?;
        self.scalp_num_skin_weights_per_vertex.save_binary_state(stream)?;
        self.num_iterations_per_second.save_binary_state(stream)?;
        self.max_delta_time.save_binary_state(stream)?;
        self.grid_size.save_binary_state(stream)?;
        self.simulation_bounds_padding.save_binary_state(stream)?;
        self.initial_gravity.save_binary_state(stream)?;
        self.materials.save_binary_state(stream)?;
        self.skin_points.save_binary_state(stream)?;
        // C++ writes the box as it is in memory, with the W of each vector, which is a copy of Z
        for v in [self.simulation_bounds.min, self.simulation_bounds.max] {
            Float4::new(v.get_x(), v.get_y(), v.get_z(), v.get_z()).save_binary_state(stream)?;
        }
        self.neutral_density.save_binary_state(stream)?;
        self.density_scale.save_binary_state(stream)?;
        self.max_vertices_per_strand.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.sim_vertices.restore_binary_state(stream)?;
        self.sim_strands.restore_binary_state(stream)?;
        self.render_vertices.restore_binary_state(stream)?;
        self.render_strands.restore_binary_state(stream)?;
        self.scalp_vertices.restore_binary_state(stream)?;
        let mut triangles = Vec::<[u32; 3]>::new();
        triangles.restore_binary_state(stream)?;
        self.scalp_triangles = triangles.into_iter().map(|idx| IndexedTriangleNoMaterial { idx }).collect();
        self.scalp_inverse_bind_pose.restore_binary_state(stream)?;
        self.scalp_skin_weights.restore_binary_state(stream)?;
        self.scalp_num_skin_weights_per_vertex.restore_binary_state(stream)?;
        self.num_iterations_per_second.restore_binary_state(stream)?;
        self.max_delta_time.restore_binary_state(stream)?;
        self.grid_size.restore_binary_state(stream)?;
        self.simulation_bounds_padding.restore_binary_state(stream)?;
        self.initial_gravity.restore_binary_state(stream)?;
        self.materials.restore_binary_state(stream)?;
        self.skin_points.restore_binary_state(stream)?;
        for v in [&mut self.simulation_bounds.min, &mut self.simulation_bounds.max] {
            let mut memory = Float4::default();
            memory.restore_binary_state(stream)?;
            *v = Vec3::new(memory.x, memory.y, memory.z);
        }
        self.neutral_density.restore_binary_state(stream)?;
        self.density_scale.restore_binary_state(stream)?;
        self.max_vertices_per_strand.restore_binary_state(stream)?;
        self.validate_stream()
    }
}

impl HairSettings {
    /// [`validate`](Self::validate) for settings with calculated members. Without them there is nothing to protect:
    /// `init` checks what it reads.
    fn validate_stream(&self) -> Result<()> {
        if self.skin_points.is_empty() && self.neutral_density.is_empty() && self.max_vertices_per_strand == 0 {
            return Ok(());
        }
        self.validate().map_err(|error: HairError| Error::new(ErrorKind::InvalidData, error))
    }
}
