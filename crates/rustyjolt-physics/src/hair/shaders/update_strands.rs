// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `HairUpdateStrands.hlsl`

use crate::hair::shaders::HairUpdateStrands;
use crate::hair::shaders::common::load_materials;
use crate::hair::shaders::common::{
    get_strand_material_index, get_strand_vertex_count, get_vertex_inv_mass, get_vertex_strand_fraction,
};
use crate::hair::structs::{HairMaterial, HairPosition};
use rustyjolt_compute::cpu::Threads;
use rustyjolt_compute::hlsl::{
    Float3, Float4, quat_conjugate, quat_decompress, quat_imaginary_mul_quat, quat_mul_quat, quat_rotate_axis_z,
};
use rustyjolt_math::{square, std_min};

/// Keeps a vertex within `max_dist` of the root. C++: `ApplyLRA`
#[inline(always)]
fn apply_lra(x0: Float3, max_dist: f32, v0: &mut HairPosition) {
    let delta = v0.position - x0;
    let delta_len_sq = delta.dot(delta);
    if delta_len_sq > square(max_dist) {
        v0.position = x0 + delta * max_dist / delta_len_sq.sqrt();
    }
}

/// C++: `ApplyStretchShear`
#[inline(always)]
fn apply_stretch_shear(
    v0: &mut HairPosition,
    v1: &mut HairPosition,
    length01: f32,
    inv_mass0: f32,
    inv_mass1: f32,
    material: &HairMaterial,
) {
    // Inertia of a thin rod of length L ~ m * L^2, we take the maximum mass of the two vertices
    let rod_inv_mass = std_min(inv_mass0, inv_mass1) / material.inertia_multiplier; // / L^2, which we'll apply later

    // Equation 37 from "Position and Orientation Based Cosserat Rods" - Kugelstadt and Schoemer - SIGGRAPH 2016
    let denom = inv_mass0 + inv_mass1 + 4.0 * rod_inv_mass /* / L^2 * L^2 cancels */
        + material.stretch_compliance_inv_delta_time_sq;
    if denom >= 1.0e-12 {
        let x0 = v0.position;
        let x1 = v1.position;
        let mut rotation1 = v0.rotation;
        let d3 = quat_rotate_axis_z(rotation1);
        let delta = (x1 - x0 - d3 * length01) / denom;
        v0.position = x0 + inv_mass0 * delta;
        v1.position = x1 - inv_mass1 * delta;
        // q * e3_bar = q * (0, 0, -1, 0) = [-qy, qx, -qw, qz]
        let q_e3_bar = Float4::new(-rotation1.y, rotation1.x, -rotation1.w, rotation1.z);
        rotation1 += (2.0 * rod_inv_mass / length01/* / L^2 * L => / L */) * quat_imaginary_mul_quat(delta, q_e3_bar);
        v0.rotation = rotation1.normalize();
    }
}

/// C++: `ApplyBendTwist`
#[inline(always)]
#[allow(clippy::too_many_arguments)] // The arguments of C++
fn apply_bend_twist(
    v0: &mut HairPosition,
    v1: &mut HairPosition,
    omega0: Float4,
    length01: f32,
    length12: f32,
    strand_fraction1: f32,
    inv_mass0: f32,
    inv_mass1: f32,
    inv_mass2: f32,
    material: &HairMaterial,
) {
    // Inertia of a thin rod of length L ~ m * L^2, we take the maximum mass of the two vertices
    let rod_inv_mass = std_min(inv_mass0, inv_mass1) / (material.inertia_multiplier * square(length01));
    let rod2_inv_mass = std_min(inv_mass1, inv_mass2) / (material.inertia_multiplier * square(length12));

    // Calculate multiplier for the bend compliance based on strand fraction
    let fraction = strand_fraction1 * 3.0;
    // C++ has no limit and reads a fifth element when the fraction is 1
    let idx = (fraction as u32).min(2);
    let fraction = fraction - idx as f32;
    let m = material.bend_compliance_multiplier;
    let m = [m.x, m.y, m.z, m.w];
    let multiplier = m[idx as usize] * (1.0 - fraction) + m[idx as usize + 1] * fraction;

    // Equation 40 from "Position and Orientation Based Cosserat Rods" - Kugelstadt and Schoemer - SIGGRAPH 2016
    let denom = rod_inv_mass + rod2_inv_mass + material.bend_compliance_inv_delta_time_sq * multiplier;
    if denom >= 1.0e-12 {
        let mut rotation1 = v0.rotation;
        let mut rotation2 = v1.rotation;
        let omega = quat_mul_quat(quat_conjugate(rotation1), rotation2);
        let omega_min_omega0 = omega - omega0;
        let omega_plus_omega0 = omega + omega0;
        // Take the shortest of the two rotations
        let mut delta_omega = if omega_plus_omega0.dot(omega_plus_omega0) < omega_min_omega0.dot(omega_min_omega0) {
            omega_plus_omega0
        } else {
            omega_min_omega0
        };
        delta_omega /= denom;
        delta_omega.w = 0.0; // Scalar part needs to be zero because the real part of the Darboux vector doesn't vanish, see text between eq. 39 and 40.
        let delta_rod2 = rod2_inv_mass * quat_mul_quat(rotation1, delta_omega);
        rotation1 += rod_inv_mass * quat_mul_quat(rotation2, delta_omega);
        rotation2 -= delta_rod2;
        v0.rotation = rotation1.normalize();
        v1.rotation = rotation2.normalize();
    }
}

pub(super) fn update_strands(s: &mut HairUpdateStrands, threads: Threads) {
    let materials = load_materials(s.materials);
    let num_strands = s.context.num_strands;

    for strand_idx in threads.x() {
        // Check if this is a valid strand
        if strand_idx >= num_strands {
            continue;
        }
        let strand_vtx_count = get_strand_vertex_count(s.strand_vertex_counts, strand_idx);

        // Load the material
        let material = &materials[get_strand_material_index(s.strand_material_index, strand_idx) as usize];
        let enable_lra = material.enable_lra != 0;

        // Load the first two vertices
        let mut vtx_idx_to_load = strand_idx;
        let mut inv_mass0 = get_vertex_inv_mass(s.vertices_fixed, vtx_idx_to_load);
        let mut length0 = s.initial_lengths.get(vtx_idx_to_load);
        let mut v0 = s.positions.get(vtx_idx_to_load);

        // LRA: Vertex everything is attached to
        let x0 = s.initial_positions.get(vtx_idx_to_load);

        // LRA: Tracks the distance from the first vertex
        let mut max_dist = length0;

        vtx_idx_to_load = vtx_idx_to_load.wrapping_add(num_strands);
        let mut inv_mass1 = get_vertex_inv_mass(s.vertices_fixed, vtx_idx_to_load);
        let mut strand_fraction1 = get_vertex_strand_fraction(s.strand_fractions, vtx_idx_to_load);
        let mut length1 = s.initial_lengths.get(vtx_idx_to_load);
        let mut v1 = s.positions.get(vtx_idx_to_load);

        // Process 2nd vertex
        if enable_lra && inv_mass1 > 0.0 {
            apply_lra(x0, max_dist, &mut v1);
        }
        max_dist += length1;

        let mut vtx_idx_to_retire = strand_idx;
        for _ in 2..strand_vtx_count {
            // Get the initial rotation difference from the middle vertex
            let omega0 = quat_decompress(s.omega0s.get(vtx_idx_to_load));

            // Load the next vertex
            vtx_idx_to_load = vtx_idx_to_load.wrapping_add(num_strands);
            let inv_mass2 = get_vertex_inv_mass(s.vertices_fixed, vtx_idx_to_load);
            let strand_fraction2 = get_vertex_strand_fraction(s.strand_fractions, vtx_idx_to_load);
            let length2 = s.initial_lengths.get(vtx_idx_to_load);
            let mut v2 = s.positions.get(vtx_idx_to_load);

            // Process newly added vertex
            if enable_lra && inv_mass2 > 0.0 {
                apply_lra(x0, max_dist, &mut v2);
            }
            max_dist += length2;

            // Stitched mode as per Strand-based Hair System - Pedersen - SIGGRAPH 2022
            apply_stretch_shear(&mut v1, &mut v2, length1, inv_mass1, inv_mass2, material);
            apply_stretch_shear(&mut v0, &mut v1, length0, inv_mass0, inv_mass1, material);
            apply_bend_twist(
                &mut v0,
                &mut v1,
                omega0,
                length0,
                length1,
                strand_fraction1,
                inv_mass0,
                inv_mass1,
                inv_mass2,
                material,
            );

            // Retire vertex
            s.positions.set(vtx_idx_to_retire, v0);
            vtx_idx_to_retire = vtx_idx_to_retire.wrapping_add(num_strands);

            // Shift the vertices
            inv_mass0 = inv_mass1;
            inv_mass1 = inv_mass2;
            strand_fraction1 = strand_fraction2;
            length0 = length1;
            length1 = length2;
            v0 = v1;
            v1 = v2;
        }

        // Retire 2nd to last vertex
        s.positions.set(vtx_idx_to_retire, v0);
        vtx_idx_to_retire = vtx_idx_to_retire.wrapping_add(num_strands);

        // Cannot calculate rotation for last vertex, take the 2nd last
        v1.rotation = v0.rotation;

        // Retire last vertex
        s.positions.set(vtx_idx_to_retire, v1);
    }
}

#[cfg(test)]
mod tests {
    use super::apply_lra;
    use crate::hair::shaders::{HAIR_SHADERS, HairIntegrate, HairUpdateStrands, hair_register_shaders};
    use crate::hair::structs::{HairMaterial, HairPosition, HairUpdateContext};
    use rustyjolt_compute::cpu::{ComputeSystemCPU, EBindingType, Slot, Slots, Threads};
    use rustyjolt_compute::hlsl::{Float3, Float4, quat_decompress};
    use rustyjolt_compute::{ComputeSystem, EBufferType, ShaderType};
    use rustyjolt_testkit::{Golden, In, Out};

    /// A vertex at exactly the largest distance stays. To project it would move it: `x0 + (v - x0)` is not `v` here.
    #[test]
    fn lra_at_the_largest_distance() {
        let root = Float3::new(1.0e8, 0.0, 0.0);
        let mut vertex = HairPosition { position: Float3::new(1.0, 0.0, 0.0), ..Default::default() };
        apply_lra(root, 1.0e8, &mut vertex);
        assert_eq!(vertex.position, Float3::new(1.0, 0.0, 0.0));
    }

    /// The words of a buffer: the length, then for each 32 words a mask and the words that are not zero.
    fn buffer(i: &mut In) -> Vec<u32> {
        let mut words = vec![0; i.u32() as usize];
        for chunk in words.chunks_mut(32) {
            let mask = i.u32();
            for (bit, word) in chunk.iter_mut().enumerate() {
                if mask & (1 << bit) != 0 {
                    *word = i.u32();
                }
            }
        }
        words
    }

    /// Dispatches one group of the shader `name`. All RW buffers have floats.
    fn run(system: &ComputeSystemCPU, name: &str, i: &mut In, o: &mut Out) {
        let shader = HAIR_SHADERS.iter().find(|shader| shader.name == name).unwrap();
        let mut queue = system.create_compute_queue().unwrap();
        queue.set_shader(&system.create_compute_shader(name, shader.group_size).unwrap());
        let mut written = Vec::new();
        for binding in shader.bindings {
            let words = buffer(i);
            let buffer_type = match binding.binding_type {
                EBindingType::ConstantBuffer => EBufferType::ConstantBuffer,
                EBindingType::Buffer => EBufferType::Buffer,
                EBindingType::RWBuffer => EBufferType::RWBuffer,
            };
            let buffer = system.create_compute_buffer(buffer_type, words.len(), 1, Some(&words)).unwrap();
            match binding.binding_type {
                EBindingType::ConstantBuffer => queue.set_constant_buffer(binding.name, Some(&buffer)),
                EBindingType::Buffer => queue.set_buffer(binding.name, Some(&buffer)),
                EBindingType::RWBuffer => {
                    queue.set_rw_buffer(binding.name, Some(&buffer));
                    written.push(buffer);
                }
            }
        }
        queue.dispatch([1, 1, 1]);
        queue.execute_and_wait().unwrap();
        for buffer in written {
            let read_back = buffer.create_read_back_buffer().unwrap();
            read_back.read_words().unwrap().into_iter().for_each(|word| o.f32(f32::from_bits(word)));
        }
    }

    /// See `oracle/src/PhysHairShadersSolver.cpp`.
    #[test]
    fn golden_solver() {
        let mut system = ComputeSystemCPU::default();
        hair_register_shaders(&mut system);
        let golden = Golden::load("phys.hair_shaders_solver");
        for (function, name) in [
            ("integrate", "HairIntegrate"),
            ("update_strands", "HairUpdateStrands"),
            ("update_velocity", "HairUpdateVelocity"),
            ("update_velocity_integrate", "HairUpdateVelocityIntegrate"),
        ] {
            golden.check(function, |i, o| run(&system, name, i, o));
        }
    }

    /// One strand of 3 vertices with the fraction byte and the bend compliance multipliers of its middle vertex.
    fn bend(fraction: u32, multiplier: [f32; 4]) -> Vec<u32> {
        let context = HairUpdateContext { num_strands: 1, ..Default::default() };
        let mut context_words = vec![0; HairUpdateContext::WORDS];
        context.write(&mut context_words);
        let material = HairMaterial {
            bend_compliance_multiplier: Float4::new(multiplier[0], multiplier[1], multiplier[2], multiplier[3]),
            bend_compliance_inv_delta_time_sq: 1.0,
            inertia_multiplier: 10.0,
            ..Default::default()
        };
        let mut material_words = vec![0; HairMaterial::WORDS];
        material.write(&mut material_words);
        let fractions = [fraction << 8];
        let lengths = [1.0_f32.to_bits(); 3];
        let identity = quat_compress_identity();
        let omega0s = [identity; 3];
        let mut positions = vec![0; 3 * HairPosition::WORDS];
        for (i, words) in positions.as_chunks_mut::<{ HairPosition::WORDS }>().0.iter_mut().enumerate() {
            let rotation = Float4::new(0.5 * i as f32, 0.25, 0.0, 1.0).normalize();
            HairPosition { position: Float3::new(0.0, 0.0, i as f32), rotation }.write(words);
        }
        let slots = Slots::new(vec![
            Slot::Read(&context_words),
            Slot::Read(&[]),
            Slot::Read(&fractions),
            Slot::Read(&[]),
            Slot::Read(&omega0s),
            Slot::Read(&lengths),
            Slot::Read(&[3]),
            Slot::Read(&[]),
            Slot::Read(&material_words),
            Slot::Write(&mut positions),
        ]);
        (HairUpdateStrands::SHADER.dispatch)(slots, Threads([32, 1, 1]));
        positions
    }

    /// A compressed identity: the largest component is w, the others are 0.
    fn quat_compress_identity() -> u32 {
        let identity = (3 << 29) | 255 | (255 << 9) | (255 << 18);
        assert_eq!(quat_decompress(identity), Float4::new(0.0, 0.0, 0.0, 1.0));
        identity
    }

    /// C++ reads past the multipliers here. With a weight of 0 for that element the result is the last multiplier.
    #[test]
    fn middle_vertex_at_the_tip_has_the_last_multiplier() {
        let multiplier = [1.0, 2.0, 3.0, 7.0];
        assert_eq!(bend(255, multiplier), bend(0, [7.0; 4]));
        assert_ne!(bend(255, multiplier), bend(0, [1.0; 4]));
    }

    /// C++ divides by zero.
    #[test]
    fn no_strands() {
        let mut positions = [1.0_f32.to_bits(); 14];
        let slots = Slots::new(vec![
            Slot::Read(&[0, 64]),
            Slot::Read(&[]),
            Slot::Read(&[]),
            Slot::Read(&[]),
            Slot::Read(&[]),
            Slot::Read(&[]),
            Slot::Read(&[]),
            Slot::Read(&[]),
            Slot::Write(&mut positions),
            Slot::Write(&mut []),
        ]);
        (HairIntegrate::SHADER.dispatch)(slots, Threads([64, 1, 1]));
        assert_eq!(positions, [1.0_f32.to_bits(); 14]);
    }
}
