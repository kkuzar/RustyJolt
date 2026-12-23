// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `HairSettings::InitCompute`

use crate::hair::{HAIR_NUM_SVERTEX_INFLUENCES, HairError, HairSVertexInfluence, HairSettings, NO_INFLUENCE};
use rustyjolt_compute::hlsl::Float3;
use rustyjolt_compute::{ComputeBuffer, ComputeSystem, EBufferType, ShaderType, create_buffer};
use rustyjolt_math::Vec4;
use std::sync::Arc;

/// The buffers of a groom, which all its hairs share. In C++ they are members of `HairSettings`.
///
/// Vertex `v` of strand `s` is at `s + v * number of strands`.
pub struct HairBuffers {
    /// The settings. They cannot change any more.
    pub settings: Arc<HairSettings>,
    /// The scalp in the modeled pose. `None` without skinning.
    pub scalp_vertices: Option<Arc<dyn ComputeBuffer>>,
    /// Three indices per triangle. `None` when the hair is not attached to a scalp.
    pub scalp_triangles: Option<Arc<dyn ComputeBuffer>>,
    /// `None` without skinning.
    pub scalp_skin_weights: Option<Arc<dyn ComputeBuffer>>,
    /// `None` when the hair is not attached to a scalp.
    pub skin_points: Option<Arc<dyn ComputeBuffer>>,
    /// One bit per vertex. The unused places of short strands are fixed too.
    pub vertices_fixed: Arc<dyn ComputeBuffer>,
    /// The positions in the modeled pose.
    pub vertices_position: Arc<dyn ComputeBuffer>,
    /// The compressed Bishop frames.
    pub vertices_bishop: Arc<dyn ComputeBuffer>,
    /// The compressed rotations between the rods.
    pub vertices_omega0: Arc<dyn ComputeBuffer>,
    /// The lengths of the rods.
    pub vertices_length: Arc<dyn ComputeBuffer>,
    /// One byte per vertex.
    pub vertices_strand_fraction: Arc<dyn ComputeBuffer>,
    /// One byte per strand.
    pub strand_vertex_counts: Arc<dyn ComputeBuffer>,
    /// One byte per strand.
    pub strand_material_index: Arc<dyn ComputeBuffer>,
    /// One number per cell of the grid.
    pub neutral_density: Arc<dyn ComputeBuffer>,
    /// The influences of all render vertices.
    pub svertex_influences: Arc<dyn ComputeBuffer>,
}

impl HairSettings {
    /// Checks the settings and creates the buffers. Call it after [`init`](Self::init).
    pub fn init_compute(self: &Arc<Self>, system: &dyn ComputeSystem) -> Result<Arc<HairBuffers>, HairError> {
        self.validate()?;

        // Optional: We can attach the roots of the hairs to the scalp
        let (mut scalp_triangles, mut skin_points, mut scalp_vertices, mut scalp_skin_weights) =
            (None, None, None, None);
        if !self.scalp_triangles.is_empty() && !self.skin_points.is_empty() {
            let indices: Vec<u32> = self.scalp_triangles.iter().flat_map(|t| t.idx).collect();
            scalp_triangles = Some(buffer(system, &indices)?);
            skin_points = Some(buffer(system, &self.skin_points)?);

            // We can skin the scalp or the skinned vertices can be provided externally
            if !self.scalp_vertices.is_empty()
                && !self.scalp_inverse_bind_pose.is_empty()
                && !self.scalp_skin_weights.is_empty()
            {
                let vertices: Vec<_> = self.scalp_vertices.iter().map(|v| Float3::new(v.x, v.y, v.z)).collect();
                scalp_vertices = Some(buffer(system, &vertices)?);
                scalp_skin_weights = Some(buffer(system, &self.scalp_skin_weights)?);
            }
        }

        // The number of vertices and the material index of every strand, one byte each
        let num_strands = self.sim_strands.len();
        let mut strand_vertex_counts = vec![0_u32; num_strands.div_ceil(4)];
        let mut strand_material_index = vec![0_u32; num_strands.div_ceil(4)];
        for (i, strand) in self.sim_strands.iter().enumerate() {
            strand_vertex_counts[i / 4] |= strand.vertex_count() << ((i % 4) * 8);
            strand_material_index[i / 4] |= strand.material_index << ((i % 4) * 8);
        }

        // Create buffers that contain information about the rest pose of the hair
        // Rearrange vertices so that the first vertices of all strands are grouped together, then the second vertices, etc.
        // The places that a short strand does not use are zero and fixed; in C++ they are undefined.
        let num_vertices = self.get_num_vertices_padded() as usize;
        let mut position = vec![Float3::default(); num_vertices];
        let mut bishop = vec![0_u32; num_vertices];
        let mut omega0 = vec![0_u32; num_vertices];
        let mut fixed = vec![0_u32; num_vertices.div_ceil(32)];
        let mut length = vec![0.0_f32; num_vertices];
        let mut strand_fraction = vec![0_u32; num_vertices.div_ceil(4)];
        for (s, strand) in self.sim_strands.iter().enumerate() {
            let vertices = &self.sim_vertices[strand.start_vtx as usize..strand.end_vtx as usize];
            for v in 0..self.max_vertices_per_strand as usize {
                let idx = v * num_strands + s;
                let Some(in_v) = vertices.get(v) else {
                    fixed[idx >> 5] |= 1 << (idx & 31);
                    continue;
                };

                position[idx] = Float3::new(in_v.position.x, in_v.position.y, in_v.position.z);
                bishop[idx] = Vec4::from(in_v.bishop).compress_unit_vector();
                omega0[idx] = Vec4::from(in_v.omega0).compress_unit_vector();
                length[idx] = in_v.length;
                if in_v.inv_mass <= 0.0 {
                    fixed[idx >> 5] |= 1 << (idx & 31);
                }
                strand_fraction[idx >> 2] |= ((in_v.strand_fraction * 255.0) as u32) << ((idx & 3) << 3);
            }
        }

        // Calculate a map from render vertex to strand index
        let mut vertex_to_strand = vec![0; self.sim_vertices.len()];
        for (s, strand) in (0..).zip(&self.sim_strands) {
            vertex_to_strand[strand.start_vtx as usize..strand.end_vtx as usize].fill(s);
        }

        // Create buffer for simulated vertex influences
        let mut influences = Vec::with_capacity(self.render_vertices.len() * HAIR_NUM_SVERTEX_INFLUENCES);
        for inf in self.render_vertices.iter().flat_map(|v| &v.influences) {
            // Remap vertex index to reflect the transposing of the position buffer. The shader doesn't check if weight is
            // zero, it just takes the vertex. So an unused influence points to something.
            let vertex_index = if inf.vertex_index == NO_INFLUENCE {
                0
            } else {
                let strand_idx = vertex_to_strand[inf.vertex_index as usize];
                let start_vtx = self.sim_strands[strand_idx as usize].start_vtx;
                strand_idx + (inf.vertex_index - start_vtx) * num_strands as u32
            };
            let p = inf.relative_position;
            influences.push(HairSVertexInfluence {
                vertex_index,
                relative_position: Float3::new(p.x, p.y, p.z),
                weight: inf.weight,
            });
        }

        Ok(Arc::new(HairBuffers {
            settings: self.clone(),
            scalp_vertices,
            scalp_triangles,
            scalp_skin_weights,
            skin_points,
            vertices_fixed: buffer(system, &fixed)?,
            vertices_position: buffer(system, &position)?,
            vertices_bishop: buffer(system, &bishop)?,
            vertices_omega0: buffer(system, &omega0)?,
            vertices_length: buffer(system, &length)?,
            vertices_strand_fraction: buffer(system, &strand_fraction)?,
            strand_vertex_counts: buffer(system, &strand_vertex_counts)?,
            strand_material_index: buffer(system, &strand_material_index)?,
            neutral_density: buffer(system, &self.neutral_density)?,
            svertex_influences: buffer(system, &influences)?,
        }))
    }
}

/// A buffer that a shader reads.
fn buffer<T: ShaderType>(system: &dyn ComputeSystem, data: &[T]) -> Result<Arc<dyn ComputeBuffer>, HairError> {
    Ok(create_buffer(system, EBufferType::Buffer, data)?)
}
