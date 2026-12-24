// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Where a vertex is during an update: each group of `optimize` that runs in parallel has a chunk of its own, so that
//! one lock is enough. C++ does not need it.

use crate::soft_body::SoftBodySharedSettings;
use std::ops::Range;

/// The number of positions in a chunk, which is the most that a parallel group can have.
pub(crate) const CHUNK_SIZE: usize = 256;

/// Made once for a soft body.
#[derive(Debug, Default)]
pub(crate) struct Layout {
    /// For each vertex `chunk << 8 | slot`.
    pub address: Box<[u32]>,
    /// The vertices of each chunk in the order of the slots. Chunk `i` is that of parallel group `i`. The chunks after
    /// these have the other vertices; there is at least one.
    pub chunks: Box<[Box<[u32]>]>,
    /// The rod states of each group of `optimize`, also the last one. Chunk `i` has those of group `i`.
    pub rods: Box<[Range<u32>]>,
}

impl Layout {
    /// The settings must have passed `validate`.
    pub fn new(settings: &SoftBodySharedSettings) -> Self {
        const UNSET: u32 = u32::MAX;
        let groups = &settings.update_groups;
        let mut address = vec![UNSET; settings.vertices.len()];
        let mut chunks: Vec<Box<[u32]>> = Vec::new();
        let mut rods = Vec::with_capacity(groups.len());
        let mut start = [0; 6];
        for (group, chunk) in groups.iter().zip(0_u32..) {
            let end = [
                group.edge_end_index,
                group.lra_end_index,
                group.rod_stretch_shear_end_index,
                group.dihedral_bend_end_index,
                group.volume_end_index,
                group.skinned_end_index,
            ]
            .map(|end| end as usize);
            let [edges, lra, rod_range, dihedral, volume, skinned] = std::array::from_fn(|i| start[i]..end[i]);
            start = end;
            rods.push(rod_range.start as u32..rod_range.end as u32);
            if chunk as usize + 1 == groups.len() {
                break; // The last group does not run in parallel
            }
            // In the order of the first use
            let vertices = (settings.edge_constraints[edges].iter().flat_map(|c| c.vertex))
                .chain(settings.lra_constraints[lra].iter().flat_map(|c| c.vertex))
                .chain(settings.rod_stretch_shear_constraints[rod_range].iter().flat_map(|c| c.vertex))
                .chain(settings.dihedral_bend_constraints[dihedral].iter().flat_map(|c| c.vertex))
                .chain(settings.volume_constraints[volume].iter().flat_map(|c| c.vertex))
                .chain(settings.skinned_constraints[skinned].iter().map(|c| c.vertex));
            let mut chunk_vertices = Vec::new();
            for v in vertices {
                if address[v as usize] == UNSET {
                    address[v as usize] = chunk << 8 | chunk_vertices.len() as u32;
                    chunk_vertices.push(v);
                }
            }
            chunks.push(chunk_vertices.into());
        }
        let mut chunk_vertices = Vec::new();
        for (slot, v) in address.iter_mut().zip(0..).filter(|(slot, _)| **slot == UNSET) {
            if chunk_vertices.len() == CHUNK_SIZE {
                chunks.push(std::mem::take(&mut chunk_vertices).into());
            }
            *slot = (chunks.len() as u32) << 8 | chunk_vertices.len() as u32;
            chunk_vertices.push(v);
        }
        chunks.push(chunk_vertices.into());
        Self { address: address.into(), chunks: chunks.into(), rods: rods.into() }
    }
}
