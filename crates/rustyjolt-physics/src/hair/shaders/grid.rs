// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `HairGridClear.hlsl`, `HairGridAccumulate.hlsl` and `HairGridNormalize.hlsl`

use crate::hair::shaders::common::{
    FIXED_TO_FLOAT, FLOAT_TO_FIXED, grid_index_to_buffer_index, grid_position_to_index_and_fraction, is_vertex_fixed,
};
use crate::hair::shaders::{HairGridAccumulate, HairGridClear, HairGridNormalize};
use rustyjolt_compute::ViewMut;
use rustyjolt_compute::cpu::Threads;
use rustyjolt_compute::hlsl::{Float3, Float4, Int4};

pub(super) fn clear(s: &mut HairGridClear, threads: Threads) {
    for index in threads.x() {
        if index >= s.context.num_grid_points {
            continue;
        }
        s.velocity_and_density.set(index, Int4::default());
    }
}

/// Adds to the 4 words of cell `index`, and wraps around.
fn atomic_add_velocity_and_density(grid: &mut ViewMut<i32>, index: u32, value: Int4) {
    let index = index.wrapping_mul(4);
    grid.add(index, value.x);
    grid.add(index.wrapping_add(1), value.y);
    grid.add(index.wrapping_add(2), value.z);
    grid.add(index.wrapping_add(3), value.w);
}

pub(super) fn accumulate(s: &mut HairGridAccumulate, threads: Threads) {
    let c = &s.context;
    for i in threads.x() {
        // Check that we are processing a valid vertex
        let vtx = i.wrapping_add(c.num_strands); // Skip the root of each strand, it's fixed
        if vtx >= c.num_vertices || is_vertex_fixed(s.vertices_fixed, vtx) {
            continue;
        }

        // Convert position to grid index and fraction
        let (index, ma) = grid_position_to_index_and_fraction(c, s.positions.get(vtx).position);
        let a = Float3::new(1.0, 1.0, 1.0) - ma;

        // Get velocity
        let velocity_and_density = Float4::from_float3(s.velocities.get(vtx).velocity, 1.0) * FLOAT_TO_FIXED as f32;

        // Calculate contribution of density and velocity for each cell
        let stride = c.grid_stride;
        let adr_000 = grid_index_to_buffer_index(c, index);
        let adr_100 = adr_000.wrapping_add(1);
        let adr_010 = adr_000.wrapping_add(stride.y);
        let adr_110 = adr_010.wrapping_add(1);
        let cells = [
            (adr_000, a.x * a.y * a.z),
            (adr_100, ma.x * a.y * a.z),
            (adr_010, a.x * ma.y * a.z),
            (adr_110, ma.x * ma.y * a.z),
            (adr_000.wrapping_add(stride.z), a.x * a.y * ma.z),
            (adr_100.wrapping_add(stride.z), ma.x * a.y * ma.z),
            (adr_010.wrapping_add(stride.z), a.x * ma.y * ma.z),
            (adr_110.wrapping_add(stride.z), ma.x * ma.y * ma.z),
        ];
        for (address, weight) in cells {
            let value = (weight * velocity_and_density).round().to_int4();
            atomic_add_velocity_and_density(&mut s.velocity_and_density, address, value);
        }
    }
}

pub(super) fn normalize(s: &mut HairGridNormalize, threads: Threads) {
    for index in threads.x() {
        if index >= s.context.num_grid_points {
            continue;
        }

        // Convert from fixed point back to float and divide velocity by density to get average velocity
        let mut v = s.velocity_and_density.get(index).to_float4() * FIXED_TO_FLOAT;
        let density = v.w;
        if density > 1.0e-12 {
            v.x /= density;
            v.y /= density;
            v.z /= density;
        }
        s.velocity_and_density.set(index, v.as_int());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hair::structs::{HairPosition, HairUpdateContext, HairVelocity};
    use rustyjolt_compute::ShaderType;
    use rustyjolt_compute::cpu::{Slot, Slots};
    use rustyjolt_compute::hlsl::UInt3;

    fn words<T: ShaderType>(value: T) -> Vec<u32> {
        let mut words = vec![0; T::WORDS];
        value.write(&mut words);
        words
    }

    /// Each weight is `(x * y) * z`, as C++ writes it. Here every other order gives other bits, and the velocity makes
    /// them visible in the fixed point.
    #[test]
    fn order_of_the_weights() {
        let ma = [15_513_868_u32, 11_809_558, 14_038_446].map(|bits| bits as f32 / (1 << 24) as f32);
        let context = words(HairUpdateContext {
            num_vertices: 1,
            grid_stride: UInt3::new(1, 2, 4),
            grid_size_min1: Float3::new(1.0, 1.0, 1.0),
            grid_scale: Float3::new(1.0, 1.0, 1.0),
            ..Default::default()
        });
        let position = HairPosition { position: Float3::new(ma[0], ma[1], ma[2]), ..Default::default() };
        let positions = words(position);
        const SPEED: f32 = (1 << 20) as f32;
        let velocity = HairVelocity { velocity: Float3::new(SPEED, SPEED, SPEED), ..Default::default() };
        let velocities = words(velocity);
        let mut grid = [0; 32];
        let slots = vec![
            Slot::Read(&context),
            Slot::Read(&[0]),
            Slot::Read(&positions),
            Slot::Read(&velocities),
            Slot::Write(&mut grid),
        ];
        (HairGridAccumulate::SHADER.dispatch)(Slots::new(slots), Threads([1, 1, 1]));
        for (cell, words) in grid.as_chunks::<4>().0.iter().enumerate() {
            let [x, y, z] = [0, 1, 2].map(|i| if cell & (1 << i) != 0 { ma[i] } else { 1.0 - ma[i] });
            let weight = (x * y) * z;
            assert!(weight != x * (y * z) && weight != (x * z) * y, "cell {cell} does not show the order");
            let momentum = (weight * SPEED * FLOAT_TO_FIXED as f32).round() as i32 as u32;
            let density = (weight * FLOAT_TO_FIXED as f32).round() as u32;
            assert_eq!(words, &[momentum, momentum, momentum, density], "cell {cell}");
        }
    }

    /// C++ reads and writes other memory here.
    #[test]
    fn cells_and_vertices_outside_of_the_buffers() {
        let context = |grid_stride| {
            words(HairUpdateContext {
                num_vertices: 2,
                num_grid_points: u32::MAX,
                grid_stride: UInt3::new(1, grid_stride, grid_stride),
                ..Default::default()
            })
        };
        let position = words(HairPosition::default());
        let velocity = words(HairVelocity { velocity: Float3::new(1.0, 2.0, 3.0), ..Default::default() });
        // The strides of 2^30 wrap around to cell 0 after the multiplication with 4
        for (stride, expected) in [(100, [1024, 2048, 3072, 1024]), (1 << 30, [1024, 2048, 3072, 1024])] {
            let context = context(stride);
            let mut grid = [0; 4];
            let slots = vec![
                Slot::Read(&context),
                Slot::Read(&[]),
                Slot::Read(&position),
                Slot::Read(&velocity),
                Slot::Write(&mut grid),
            ];
            // The second vertex is not in the buffers: it is not fixed, at 0 and at rest, with a density of 1
            (HairGridAccumulate::SHADER.dispatch)(Slots::new(slots), Threads([1, 1, 1]));
            assert_eq!(grid, expected);
        }
        let context = context(1);
        for shader in [HairGridClear::SHADER, HairGridNormalize::SHADER] {
            let mut grid = [7; 6];
            let slots = vec![Slot::Read(&context), Slot::Write(&mut grid)];
            (shader.dispatch)(Slots::new(slots), Threads([64, 1, 1]));
            assert_eq!(grid[4..], [7, 7], "half a cell is not there");
        }
    }
}
