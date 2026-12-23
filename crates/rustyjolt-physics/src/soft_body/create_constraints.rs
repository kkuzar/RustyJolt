// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::soft_body::{EBendType, SoftBodyError, SoftBodySharedSettings, VertexAttributes};

impl SoftBodySharedSettings {
    /// Makes constraints from the faces. It replaces the edges and adds to the bend and LRA constraints. The last
    /// attribute holds for the vertices after it. `angle_tolerance` (radians) says when two triangles form a quad, which
    /// gets shear edges. C++ has 8 degrees and [`EBendType::Distance`] by default.
    pub fn create_constraints(
        &mut self,
        vertex_attributes: &[VertexAttributes],
        bend_type: EBendType,
        angle_tolerance: f32,
    ) -> Result<(), SoftBodyError> {
        todo!()
    }

    /// Sets the rest lengths of the edges.
    pub fn calculate_edge_lengths(&mut self) -> Result<(), SoftBodyError> {
        todo!()
    }

    /// Sets the maximum distances of the LRA constraints from the straight distances.
    pub fn calculate_lra_lengths(&mut self, max_distance_multiplier: f32) -> Result<(), SoftBodyError> {
        todo!()
    }

    /// Sets the initial angles of the dihedral bend constraints.
    pub fn calculate_bend_constraint_constants(&mut self) -> Result<(), SoftBodyError> {
        todo!()
    }

    /// Sets the rest volumes of the volume constraints.
    pub fn calculate_volume_constraint_volumes(&mut self) -> Result<(), SoftBodyError> {
        todo!()
    }

    /// A cube of `grid_size` points along each axis, optimized. C++ calls it `sCreateCube`.
    pub fn create_cube(grid_size: u32, grid_spacing: f32) -> Result<Self, SoftBodyError> {
        todo!()
    }
}
