// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::hair::{HairError, HairSettings, SStrand, SVertex};

impl HairSettings {
    /// Uses all strands to render, simulates a part of them (`simulation_strands_fraction` of the material), and attaches
    /// each render vertex to the closest simulated strand of the same material. It replaces the four lists of vertices and
    /// strands. The selection is that of C++ with the library of clang.
    pub fn init_render_and_simulation_strands(
        &mut self,
        vertices: &[SVertex],
        strands: &[SStrand],
    ) -> Result<(), HairError> {
        todo!()
    }

    /// Gives all strands the same number of vertices, with equal distances, and returns the new vertices. Call it before
    /// [`init_render_and_simulation_strands`](Self::init_render_and_simulation_strands). C++: `sResample`, which replaces
    /// the vertices.
    pub fn resample(
        vertices: &[SVertex],
        strands: &mut [SStrand],
        num_vertices_per_strand: u32,
    ) -> Result<Vec<SVertex>, HairError> {
        todo!()
    }
}
