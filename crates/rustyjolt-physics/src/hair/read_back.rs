// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `Hair::ReadBackGPUState`, `LockReadBackBuffers`

use crate::hair::{Hair, HairError, HairPosition, HairVelocity};
use rustyjolt_compute::{ComputeBuffer, ComputeError, ComputeQueue, hlsl, read_buffer};
use rustyjolt_math::{Float3, Float4, Quat, Vec3, Vec4};
use std::sync::Arc;

type Buffer = Arc<dyn ComputeBuffer>;

/// The read-back buffers, which the first use creates, and the copies.
#[derive(Default)]
pub(super) struct ReadBack {
    pub scalp_vertices: Option<Buffer>,
    positions: Option<Buffer>,
    velocities: Option<Buffer>,
    velocity_and_density: Option<Buffer>,
    pub render_positions: Option<Buffer>,
    data: Data,
}

#[derive(Default)]
struct Data {
    scalp_vertices: Vec<Float3>,
    positions: Vec<Float3>,
    rotations: Vec<Quat>,
    velocities: Vec<HairVelocity>,
    velocity_and_density: Vec<Float4>,
    render_positions: Vec<Float3>,
}

/// Records the copy of `src` to `dst`, which is created when it does not exist.
fn schedule(queue: &mut dyn ComputeQueue, dst: &mut Option<Buffer>, src: &Buffer) -> Result<Buffer, ComputeError> {
    let dst = match dst {
        Some(dst) => dst,
        None => dst.insert(src.create_read_back_buffer()?),
    };
    queue.schedule_readback(dst, src);
    Ok(dst.clone())
}

fn read_float3(buffer: &dyn ComputeBuffer) -> Result<Vec<Float3>, ComputeError> {
    Ok(read_buffer::<hlsl::Float3>(buffer)?.into_iter().map(to_float3).collect())
}

fn to_float3(v: hlsl::Float3) -> Float3 {
    Vec3::from(v).store_float3()
}

/// Copies for tests and debugging. C++ must lock them, and here they are always valid. They are empty before the first
/// [`read_back_gpu_state`](Hair::read_back_gpu_state).
impl Hair {
    /// Executes `queue`, waits, and copies the results. This is slow. After an error the copies are the old ones. To render use
    /// [`get_render_positions_cb`](Hair::get_render_positions_cb).
    pub fn read_back_gpu_state(&mut self, queue: &mut dyn ComputeQueue) -> Result<(), HairError> {
        let Self {
            scalp_vertices, buffers: Some(buffers), render_positions: Some(render_positions), read_back, ..
        } = self
        else {
            return Err(HairError::Invalid("The hair has no buffers yet".into()));
        };
        let scalp_vertices =
            scalp_vertices.as_ref().map(|src| schedule(queue, &mut read_back.scalp_vertices, src)).transpose()?;
        let positions = schedule(queue, &mut read_back.positions, &buffers.positions)?;
        let velocities = schedule(queue, &mut read_back.velocities, &buffers.velocities)?;
        let render_positions = schedule(queue, &mut read_back.render_positions, render_positions)?;
        let velocity_and_density = schedule(queue, &mut read_back.velocity_and_density, &buffers.velocity_and_density)?;
        queue.execute_and_wait()?;

        // Reorder position and velocity data
        let settings = &self.groom.settings;
        let in_positions = read_buffer::<HairPosition>(&*positions)?;
        let in_velocities = read_buffer::<HairVelocity>(&*velocities)?;
        let num_vertices = settings.sim_vertices.len();
        let mut positions = vec![Float3::default(); num_vertices];
        let mut rotations = vec![Quat::default(); num_vertices];
        let mut velocities = vec![HairVelocity::default(); num_vertices];
        for (s, strand) in settings.sim_strands.iter().enumerate() {
            for (v, out) in (strand.start_vtx as usize..strand.end_vtx as usize).enumerate() {
                let i = s + v * settings.sim_strands.len();
                positions[out] = to_float3(in_positions[i].position);
                rotations[out] = in_positions[i].rotation.into();
                velocities[out] = in_velocities[i];
            }
        }

        read_back.data = Data {
            scalp_vertices: scalp_vertices.map_or(Ok(Vec::new()), |buffer| read_float3(&*buffer))?,
            positions,
            rotations,
            velocities,
            // Without a grid, or with zero iterations, C++ leaves the grid unset; ours is zero
            velocity_and_density: read_buffer::<hlsl::Float4>(&*velocity_and_density)?
                .into_iter()
                .map(|v| Vec4::from(v).store_float4())
                .collect(),
            render_positions: match &self.render_positions_to_float3 {
                Some(to_float3) => to_float3(&*render_positions, settings.render_vertices.len())?,
                None => read_float3(&*render_positions)?,
            },
        };
        Ok(())
    }

    /// The vertices of the scalp after skinning.
    pub fn get_scalp_vertices(&self) -> &[Float3] {
        &self.read_back.data.scalp_vertices
    }

    /// The position of each of `sim_vertices`.
    pub fn get_positions(&self) -> &[Float3] {
        &self.read_back.data.positions
    }

    /// The rotation of each of `sim_vertices`.
    pub fn get_rotations(&self) -> &[Quat] {
        &self.read_back.data.rotations
    }

    /// The velocities of each of `sim_vertices`. In C++ also `GetAngularVelocities`.
    pub fn get_velocities(&self) -> &[HairVelocity] {
        &self.read_back.data.velocities
    }

    /// The velocity (x, y, z) and the density (w) of each cell of the grid.
    pub fn get_grid_velocity_and_density(&self) -> &[Float4] {
        &self.read_back.data.velocity_and_density
    }

    /// The position of each of `render_vertices`.
    pub fn get_render_positions(&self) -> &[Float3] {
        &self.read_back.data.render_positions
    }
}
