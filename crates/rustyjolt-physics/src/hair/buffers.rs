// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::hair::{HairError, HairSettings};
use rustyjolt_compute::{ComputeBuffer, ComputeSystem};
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
        todo!()
    }
}
