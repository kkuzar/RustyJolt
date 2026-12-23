// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::hair::{Hair, HairError, HairVelocity};
use rustyjolt_compute::ComputeQueue;
use rustyjolt_math::{Float3, Float4, Quat};

/// Copies for tests and debugging. C++ must lock them, and here they are always valid. They are empty before the first
/// [`read_back_gpu_state`](Hair::read_back_gpu_state).
impl Hair {
    /// Executes `queue`, waits, and copies the results. This is slow. To render use
    /// [`get_render_positions_cb`](Hair::get_render_positions_cb).
    pub fn read_back_gpu_state(&mut self, queue: &mut dyn ComputeQueue) -> Result<(), HairError> {
        todo!()
    }

    /// The vertices of the scalp after skinning.
    pub fn get_scalp_vertices(&self) -> &[Float3] {
        todo!()
    }

    /// The position of each of `sim_vertices`.
    pub fn get_positions(&self) -> &[Float3] {
        todo!()
    }

    /// The rotation of each of `sim_vertices`.
    pub fn get_rotations(&self) -> &[Quat] {
        todo!()
    }

    /// The velocities of each of `sim_vertices`. In C++ also `GetAngularVelocities`.
    pub fn get_velocities(&self) -> &[HairVelocity] {
        todo!()
    }

    /// The velocity (x, y, z) and the density (w) of each cell of the grid.
    pub fn get_grid_velocity_and_density(&self) -> &[Float4] {
        todo!()
    }

    /// The position of each of `render_vertices`.
    pub fn get_render_positions(&self) -> &[Float3] {
        todo!()
    }
}
