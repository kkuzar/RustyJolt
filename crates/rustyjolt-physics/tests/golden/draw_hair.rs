// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What hair draws. See `oracle/src/PhysDrawHair.cpp`.

use super::draw_logger::DrawLogger;
use super::hair_scenes::{GRID, HAIR_LAYER, Layers, MOVES, Random, SKIN, Scene};
use rustyjolt_compute::cpu::ComputeSystemCPU;
use rustyjolt_compute::{ComputeSystem, EBufferType, create_empty_buffer, hlsl, write_buffer};
use rustyjolt_math::*;
use rustyjolt_physics::hair::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

fn draw(i: &mut In, o: &mut Out, compute_system: &ComputeSystemCPU, shaders: &HairShaders) {
    let renderer = DrawLogger::new();
    let mut random = Random::new(i.i32() as u32);
    let bits = i.i32();
    let begin = i.i32() as u32;
    let end = i.i32();
    let colors = [
        ERenderStrandColor::PerRenderStrand,
        ERenderStrandColor::PerSimulatedStrand,
        ERenderStrandColor::GravityFactor,
        ERenderStrandColor::WorldTransformInfluence,
        ERenderStrandColor::GridVelocityFactor,
        ERenderStrandColor::GlobalPose,
        ERenderStrandColor::SkinGlobalPose,
    ];
    let color = colors[i.i32() as usize % 7];
    let steps = i.i32();

    let features = SKIN | MOVES | if bits & 2048 != 0 { GRID } else { 0 };
    let Scene { mut settings, bind_pose, external_scalp } = Scene::new(&mut random, features);
    let num_vertices = settings.render_vertices.len() as u32;
    for v in &mut settings.render_vertices {
        if v.influences[0].vertex_index == NO_INFLUENCE {
            v.influences[0].vertex_index = random.bits() % settings.sim_vertices.len() as u32;
        }
    }
    settings.render_strands.push(RStrand::new(0, num_vertices / 2));
    settings.render_strands.push(RStrand::new(num_vertices / 2, num_vertices));
    let settings = Arc::new(settings);
    let groom = settings.init_compute(compute_system).unwrap();
    let mut queue = compute_system.create_compute_queue().unwrap();

    let (mut x, y, z) = (random.range(-10.0, 10.0), random.range(-10.0, 10.0), random.range(-10.0, 10.0));
    let rotation = random.rotation(1.0);
    #[allow(clippy::useless_conversion)] // Only in single precision
    let at = |x, y, z| RVec3::from(Vec3::new(x, y, z));

    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 4,
        num_body_mutexes: 0,
        max_body_pairs: 16,
        max_contact_constraints: 16,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(Layers),
        object_layer_pair_filter: Arc::new(Layers),
    })
    .unwrap();

    let mut hair = Hair::new(groom.clone(), at(x, y, z), rotation, HAIR_LAYER);
    if external_scalp {
        let size = settings.scalp_vertices.len();
        let buffer = create_empty_buffer::<hlsl::Float3>(compute_system, EBufferType::UploadBuffer, size).unwrap();
        hair.set_scalp_vertices_cb(buffer.clone());
        hair.set_scalp_triangles_cb(groom.scalp_triangles.clone().unwrap());
        let vertices = settings.scalp_vertices.iter().map(|&v| Vec3::from(v) + random.range3(-0.02, 0.02));
        write_buffer(&*buffer, &vertices.map(hlsl::Float3::from).collect::<Vec<_>>()).unwrap();
    }
    hair.init(compute_system).unwrap();

    let joint_to_hair = random.transform(0.2, 0.1);
    for _ in 0..steps {
        let joints = Some(&bind_pose[..]);
        hair.update(1.0 / 60.0, joint_to_hair, joints, &system, shaders, compute_system, &mut *queue).unwrap();
        x += random.range(-0.1, 0.1);
        hair.set_position(at(x, y, z));
    }
    hair.read_back_gpu_state(&mut *queue).unwrap();

    // C++ swaps the grid sizes in x and z, and with more cells in x reads outside the grid. Without a grid it does not
    // initialize the current one
    let size = settings.grid_size;
    let in_range = size.get_x() <= size.get_z();
    let materials = hair.get_materials();
    let has_grid =
        in_range && materials.iter().any(Material::needs_grid) && !materials.iter().all(Material::global_pose_only);
    let draw = HairDrawSettings {
        simulation_strand_begin: begin,
        simulation_strand_end: if end == 8 { u32::MAX } else { end as u32 },
        draw_rods: bits & 1 != 0,
        draw_unloaded_rods: bits & 2 != 0,
        draw_vertex_velocity: bits & 4 != 0,
        draw_angular_velocity: bits & 8 != 0,
        draw_orientations: bits & 16 != 0,
        draw_neutral_density: bits & 32 != 0 && in_range,
        draw_grid_density: bits & 64 != 0 && has_grid,
        draw_grid_velocity: bits & 128 != 0 && has_grid,
        draw_skin_points: bits & 256 != 0,
        draw_render_strands: bits & 512 != 0,
        draw_initial_gravity: bits & 1024 != 0,
        render_strand_color: color,
    };
    hair.draw(&draw, &renderer);

    renderer.result(o);
}

#[test]
fn golden_draw() {
    let mut system = ComputeSystemCPU::default();
    hair_register_shaders(&mut system);
    let shaders = HairShaders::new(&system).unwrap();
    Golden::load("phys.draw_hair").check("draw", |i, o| draw(i, o, &system, &shaders));
}
