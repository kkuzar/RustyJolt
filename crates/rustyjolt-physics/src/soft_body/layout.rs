// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Where a vertex is during an update: each group of `optimize` that runs in parallel has a chunk of its own, so that
//! one lock is enough. C++ does not need it.

#![allow(dead_code)] // S4 uses it

use crate::soft_body::SoftBodySharedSettings;
use std::ops::Range;

/// The number of positions in a chunk, which is the most that a parallel group can have.
pub(crate) const CHUNK_SIZE: usize = 256;

/// Made once for a soft body.
#[derive(Debug, Default)]
pub(crate) struct Layout {
    /// For each vertex `chunk << 8 | slot`.
    pub address: Box<[u32]>,
    /// The number of slots that each chunk uses. Chunk `i` is that of parallel group `i`. The chunks after these have
    /// the other vertices; there is at least one.
    pub chunk_len: Box<[u32]>,
    /// The rod states of each group of `optimize`, also the last one. Chunk `i` has those of group `i`.
    pub rods: Box<[Range<u32>]>,
}

impl Layout {
    /// The settings must have passed `validate`.
    pub fn new(settings: &SoftBodySharedSettings) -> Self {
        const UNSET: u32 = u32::MAX;
        let groups = &settings.update_groups;
        let mut address = vec![UNSET; settings.vertices.len()];
        let mut chunk_len = Vec::new();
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
            let mut len = 0;
            for v in vertices {
                if address[v as usize] == UNSET {
                    address[v as usize] = chunk << 8 | len;
                    len += 1;
                }
            }
            chunk_len.push(len);
        }
        let mut len = 0;
        for slot in address.iter_mut().filter(|slot| **slot == UNSET) {
            if len == CHUNK_SIZE as u32 {
                chunk_len.push(len);
                len = 0;
            }
            *slot = (chunk_len.len() as u32) << 8 | len;
            len += 1;
        }
        chunk_len.push(len);
        Self { address: address.into(), chunk_len: chunk_len.into(), rods: rods.into() }
    }
}
