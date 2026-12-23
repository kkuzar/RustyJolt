// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `HairIntegrate.hlsl` and `HairIntegrate.h`

use crate::hair::shaders::HairIntegrate;
use crate::hair::shaders::common::{
    get_strand_material_index, get_vertex_strand_fraction, gradient_sampler_sample, grid_index_to_buffer_index,
    grid_position_to_index_and_fraction, is_vertex_fixed,
};
use crate::hair::structs::{HairMaterial, HairPosition, HairUpdateContext, HairVelocity};
use rustyjolt_compute::View;
use rustyjolt_compute::cpu::Threads;
use rustyjolt_compute::hlsl::{Float3, Float4, quat_imaginary_mul_quat};

/// All materials, so that a dispatch reads each of them only once. A strand has one byte for its material.
pub(super) fn load_materials(materials: View<HairMaterial>) -> Vec<HairMaterial> {
    let mut materials: Vec<_> = materials.iter().take(256).collect();
    materials.resize(256, HairMaterial::default());
    materials
}

/// Pulls a vertex to the average velocity of the grid and to the neutral density. C++: `ApplyGrid`
pub(super) fn apply_grid(
    context: &HairUpdateContext,
    velocity_and_density: View<Float4>,
    neutral_density: View<f32>,
    pos: &HairPosition,
    vel: &mut HairVelocity,
    material: &HairMaterial,
    strand_fraction: f32,
) {
    if material.enable_grid == 0 {
        return;
    }

    // Convert position to grid index and fraction
    let (index, ma) = grid_position_to_index_and_fraction(context, pos.position);
    let a = Float3::new(1.0, 1.0, 1.0) - ma;

    let stride = context.grid_stride;
    let adr_000 = grid_index_to_buffer_index(context, index);
    let adr_100 = adr_000.wrapping_add(1);
    let adr_010 = adr_000.wrapping_add(stride.y);
    let adr_110 = adr_010.wrapping_add(1);
    let cells = [adr_000, adr_100, adr_010, adr_110];
    let [adr_001, adr_101, adr_011, adr_111] = cells.map(|adr| adr.wrapping_add(stride.z));
    let [c000, c100, c010, c110] = cells.map(|adr| velocity_and_density.get(adr));
    let [c001, c101, c011, c111] = [adr_001, adr_101, adr_011, adr_111].map(|adr| velocity_and_density.get(adr));

    // Get average velocity at the vertex position (trilinear sample)
    let mut velocity = c000.xyz() * (a.x * a.y * a.z);
    velocity += c100.xyz() * (ma.x * a.y * a.z);
    velocity += c010.xyz() * (a.x * ma.y * a.z);
    velocity += c110.xyz() * (ma.x * ma.y * a.z);
    velocity += c001.xyz() * (a.x * a.y * ma.z);
    velocity += c101.xyz() * (ma.x * a.y * ma.z);
    velocity += c011.xyz() * (a.x * ma.y * ma.z);
    velocity += c111.xyz() * (ma.x * ma.y * ma.z);

    // Drive towards the average velocity of the cell
    vel.velocity += gradient_sampler_sample(material.grid_velocity_factor, strand_fraction) * (velocity - vel.velocity);

    // Calculate force to go towards neutral density
    // Based on eq 3 of Volumetric Methods for Simulation and Rendering of Hair - Lena Petrovic, Mark Henne and John Anderson
    let dd000 = c000.w - neutral_density.get(adr_000);
    let dd100 = c100.w - neutral_density.get(adr_100);
    let dd010 = c010.w - neutral_density.get(adr_010);
    let dd110 = c110.w - neutral_density.get(adr_110);
    let dd001 = c001.w - neutral_density.get(adr_001);
    let dd101 = c101.w - neutral_density.get(adr_101);
    let dd011 = c011.w - neutral_density.get(adr_011);
    let dd111 = c111.w - neutral_density.get(adr_111);

    let force = Float3::new(
        a.y * a.z * (dd000 - dd100)
            + ma.y * a.z * (dd010 - dd110)
            + a.y * ma.z * (dd001 - dd101)
            + ma.y * ma.z * (dd011 - dd111),
        a.x * a.z * (dd000 - dd010)
            + ma.x * a.z * (dd100 - dd110)
            + a.x * ma.z * (dd001 - dd011)
            + ma.x * ma.z * (dd101 - dd111),
        a.x * a.y * (dd000 - dd001)
            + ma.x * a.y * (dd100 - dd101)
            + a.x * ma.y * (dd010 - dd011)
            + ma.x * ma.y * (dd110 - dd111),
    );

    vel.velocity += material.grid_density_force_factor * force * context.delta_time; // / mass, but mass is 1
}

/// Gravity, damping, and one step of the position and the rotation. C++: `Integrate`
pub(super) fn integrate_vertex(
    context: &HairUpdateContext,
    pos: &mut HairPosition,
    mut vel: HairVelocity,
    material: &HairMaterial,
    strand_fraction: f32,
) {
    // Gravity
    vel.velocity += context.sub_step_gravity * gradient_sampler_sample(material.gravity_factor, strand_fraction);

    // Damping
    vel.velocity *= material.exp_linear_damping_delta_time;
    vel.angular_velocity *= material.exp_angular_damping_delta_time;

    // Integrate position
    pos.position += vel.velocity * context.delta_time;

    // Integrate rotation
    let rotation = pos.rotation;
    let delta_rotation = context.half_delta_time * quat_imaginary_mul_quat(vel.angular_velocity, rotation);
    pos.rotation = (rotation + delta_rotation).normalize();
}

pub(super) fn integrate(s: &mut HairIntegrate, threads: Threads) {
    let context = &s.context;
    if context.num_strands == 0 {
        return; // C++ divides by zero
    }
    let materials = load_materials(s.materials);

    for x in threads.x() {
        // Check if this is a valid vertex
        let vtx = x.wrapping_add(context.num_strands); // Skip the root of each strand, it's fixed
        if vtx >= context.num_vertices || is_vertex_fixed(s.vertices_fixed, vtx) {
            continue;
        }

        // Load the material
        let strand_idx = vtx % context.num_strands;
        let material = &materials[get_strand_material_index(s.strand_material_index, strand_idx) as usize];

        // Load the vertex
        let strand_fraction = get_vertex_strand_fraction(s.strand_fractions, vtx);
        let mut pos = s.positions.get(vtx);
        let mut vel = s.velocities.get(vtx);

        // Update previous position
        s.previous_positions.set(vtx, pos);

        apply_grid(context, s.velocity_and_density, s.neutral_density, &pos, &mut vel, material, strand_fraction);
        integrate_vertex(context, &mut pos, vel, material, strand_fraction);
        s.positions.set(vtx, pos);
    }
}
