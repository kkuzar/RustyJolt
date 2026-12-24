// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `HairUpdateVelocity.hlsl`, `HairUpdateVelocity.h` and `HairUpdateVelocityIntegrate.hlsl`

use crate::hair::shaders::common::{
    apply_global_pose, get_strand_material_index, get_vertex_strand_fraction, gradient_sampler_sample, is_vertex_fixed,
    load_materials,
};
use crate::hair::shaders::integrate::{apply_grid, integrate_vertex};
use crate::hair::shaders::{HairUpdateVelocity, HairUpdateVelocityIntegrate};
use crate::hair::structs::{
    HairCollisionPlane, HairCollisionShape, HairIterationContext, HairMaterial, HairPosition, HairUpdateContext,
    HairVelocity,
};
use rustyjolt_compute::View;
use rustyjolt_compute::cpu::Threads;
use rustyjolt_compute::hlsl::{
    plane_get_normal, plane_signed_distance, quat_conjugate, quat_decompress, quat_mul_quat,
};
use rustyjolt_math::std_min;

/// The velocities from the movement of the vertex, after the collision with its plane. C++: `ApplyCollisionAndUpdateVelocity`
#[allow(clippy::too_many_arguments)] // The arguments of C++ and its globals
fn apply_collision_and_update_velocity(
    context: &HairUpdateContext,
    iteration_context: &HairIterationContext,
    collision_planes: View<HairCollisionPlane>,
    collision_shapes: View<HairCollisionShape>,
    vtx: u32,
    pos: &mut HairPosition,
    previous_pos: &HairPosition,
    material: &HairMaterial,
    strand_fraction: f32,
) -> HairVelocity {
    // Update velocities
    let mut vel = HairVelocity {
        velocity: (pos.position - previous_pos.position) / context.delta_time,
        angular_velocity: context.two_div_delta_time
            * quat_mul_quat(pos.rotation, quat_conjugate(previous_pos.rotation)).xyz(),
    };

    if material.enable_collision != 0 {
        // Calculate closest point on the collision plane
        let plane = collision_planes.get(vtx);
        let distance_to_plane = plane_signed_distance(plane.plane, pos.position);
        let contact_normal = plane_get_normal(plane.plane);
        let point_on_plane = pos.position - distance_to_plane * contact_normal;

        // Calculate how much the plane moved in this time step
        let shape = collision_shapes.get(plane.shape_index);
        let plane_velocity =
            shape.linear_velocity + shape.angular_velocity.cross(point_on_plane - shape.center_of_mass);
        let plane_movement = plane_velocity.dot(contact_normal) * iteration_context.accumulated_delta_time;

        let projected_distance =
            -distance_to_plane + plane_movement + gradient_sampler_sample(material.hair_radius, strand_fraction);
        if projected_distance > 0.0 {
            // Resolve penetration
            pos.position += contact_normal * projected_distance;

            // Only update velocity when moving towards each other
            let v_relative = vel.velocity - plane_velocity;
            let v_relative_dot_normal = contact_normal.dot(v_relative);
            if v_relative_dot_normal < 0.0 {
                // Calculate normal and tangential velocity (equation 30)
                let v_normal = contact_normal * v_relative_dot_normal;
                let v_tangential = v_relative - v_normal;
                let v_tangential_length = v_tangential.length();

                // Apply friction as described in Detailed Rigid Body Simulation with Extended Position Based Dynamics - Matthias Muller et al. (modified equation 31)
                if v_tangential_length > 0.0 {
                    vel.velocity -= v_tangential
                        * std_min(
                            material.friction * projected_distance / (v_tangential_length * context.delta_time),
                            1.0,
                        );
                }

                // Apply restitution of zero (equation 35)
                vel.velocity -= v_normal;
            }
        }
    }
    vel
}

/// C++: `LimitVelocity`
fn limit_velocity(vel: &mut HairVelocity, material: &HairMaterial) {
    // Limit linear velocity
    let linear_velocity_sq = vel.velocity.dot(vel.velocity);
    if linear_velocity_sq > material.max_linear_velocity_sq {
        vel.velocity *= (material.max_linear_velocity_sq / linear_velocity_sq).sqrt();
    }

    // Limit angular velocity
    let angular_velocity_sq = vel.angular_velocity.dot(vel.angular_velocity);
    if angular_velocity_sq > material.max_angular_velocity_sq {
        vel.angular_velocity *= (material.max_angular_velocity_sq / angular_velocity_sq).sqrt();
    }
}

pub(super) fn update_velocity(s: &mut HairUpdateVelocity, threads: Threads) {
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
        let initial_pos = s.initial_positions.get(vtx);
        let initial_bishop = quat_decompress(s.initial_bishops.get(vtx));
        let global_pose_transform = s.global_pose_transforms.get(strand_idx);
        let mut pos = s.positions.get(vtx);
        let previous_pos = s.previous_positions.get(vtx);

        apply_global_pose(&mut pos, initial_pos, initial_bishop, &global_pose_transform, material, strand_fraction);
        let mut vel = apply_collision_and_update_velocity(
            context,
            &s.iteration_context,
            s.collision_planes,
            s.collision_shapes,
            vtx,
            &mut pos,
            &previous_pos,
            material,
            strand_fraction,
        );
        limit_velocity(&mut vel, material);

        // Write back vertex
        s.positions.set(vtx, pos);
        s.velocities.set(vtx, vel);
    }
}

pub(super) fn update_velocity_integrate(s: &mut HairUpdateVelocityIntegrate, threads: Threads) {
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
        let initial_pos = s.initial_positions.get(vtx);
        let initial_bishop = quat_decompress(s.initial_bishops.get(vtx));
        let global_pose_transform = s.global_pose_transforms.get(strand_idx);
        let mut pos = s.positions.get(vtx);
        let previous_pos = s.previous_positions.get(vtx);

        // HairUpdateVelocity shader
        apply_global_pose(&mut pos, initial_pos, initial_bishop, &global_pose_transform, material, strand_fraction);
        let mut vel = apply_collision_and_update_velocity(
            context,
            &s.iteration_context,
            s.collision_planes,
            s.collision_shapes,
            vtx,
            &mut pos,
            &previous_pos,
            material,
            strand_fraction,
        );
        limit_velocity(&mut vel, material);

        // HairIntegrate shader
        s.previous_positions.set(vtx, pos);
        apply_grid(context, s.velocity_and_density, s.neutral_density, &pos, &mut vel, material, strand_fraction);
        integrate_vertex(context, &mut pos, vel, material, strand_fraction);
        s.positions.set(vtx, pos);
    }
}
