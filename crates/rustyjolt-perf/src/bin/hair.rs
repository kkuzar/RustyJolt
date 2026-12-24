// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The speed of hair on the CPU backend, with one thread. `oracle/speed/Hair.cpp` measures the same scenes in C++ and
//! prints the same hashes.

#[path = "../../../rustyjolt-physics/tests/common/scene.rs"]
#[allow(dead_code)] // Only the world
mod scene;

use rustyjolt_compute::ComputeSystem;
use rustyjolt_compute::cpu::ComputeSystemCPU;
use rustyjolt_core::quick_sort;
use rustyjolt_geometry::IndexedTriangleNoMaterial;
use rustyjolt_math::{Float3, Mat44, Quat, RVec3, Real, UVec4, Vec3};
use rustyjolt_physics::hair::*;
use rustyjolt_physics::*;
use std::sync::Arc;
use std::time::Instant;

const VERTICES: u32 = 32;
const STEPS: usize = 60;

/// Strands that hang down with small waves, 50 in a row. The damping is 0: `exp` differs between systems.
fn settings(num_strands: u32) -> HairSettings {
    let material = Material {
        enable_collision: false,
        linear_damping: 0.0,
        angular_damping: 0.0,
        grid_velocity_factor: Gradient::constant(0.0),
        grid_density_force_factor: 0.0,
        ..Default::default()
    };
    let mut settings = HairSettings { materials: vec![material], ..Default::default() };
    for s in 0..num_strands {
        let (x, z) = (0.01 * (s % 50) as f32, 0.01 * (s / 50) as f32);
        for v in 0..VERTICES {
            let position = Float3::new(x + 0.002 * (v % 2) as f32, -0.01 * v as f32, z);
            settings.sim_vertices.push(SVertex::new(position, if v == 0 { 0.0 } else { 1.0 }));
        }
        settings.sim_strands.push(SStrand::new(VERTICES * s, VERTICES * (s + 1), 0));
    }
    settings
}

/// Render vertices beside the simulated ones, each with three influences.
fn add_render_vertices(settings: &mut HairSettings, count: u32) {
    let num_vertices = settings.sim_vertices.len() as u32;
    for r in 0..count {
        let first = r % (num_vertices - 2);
        let mut vertex = RVertex { position: settings.sim_vertices[first as usize].position, ..Default::default() };
        vertex.position.z += 0.001;
        for (i, influence) in vertex.influences.iter_mut().enumerate() {
            influence.vertex_index = first + i as u32;
        }
        settings.render_vertices.push(vertex);
    }
}

/// A flat scalp of 100 × 50 squares under the roots.
fn add_scalp(settings: &mut HairSettings) {
    for z in 0..=50 {
        for x in 0..=100 {
            settings.scalp_vertices.push(Float3::new(0.01 * x as f32 - 0.25, 0.0, 0.03 * z as f32 - 0.25));
        }
    }
    for z in 0..50 {
        for x in 0..100 {
            let v = x + 101 * z;
            settings.scalp_triangles.push(IndexedTriangleNoMaterial::new(v, v + 101, v + 1));
            settings.scalp_triangles.push(IndexedTriangleNoMaterial::new(v + 1, v + 101, v + 102));
        }
    }
}

/// Four boxes in the hair.
fn add_hulls(system: &PhysicsSystem) {
    for i in 0..4 {
        let corner = |c: u32| {
            let sign = |bit: u32| if c & bit != 0 { 0.05 } else { -0.05 };
            Vec3::new(sign(1), sign(2), sign(4))
        };
        let hull = ConvexHullShapeSettings::new((0..8).map(corner).collect(), DEFAULT_CONVEX_RADIUS, None);
        let hull = ConvexHullShape::from_settings(&hull).expect("a box is a hull");
        let position = RVec3::new(0.12 * i as Real, -0.2, 0.1);
        let body = BodyCreationSettings::new(hull, position, Quat::identity(), EMotionType::Static, ObjectLayer(0));
        system.get_body_interface().create_and_add_body(&body, EActivation::DontActivate).expect("there is room");
    }
}

fn hash(vertices: &[Float3]) -> u32 {
    let words = vertices.iter().flat_map(|v| [v.x, v.y, v.z]);
    words.fold(0, |hash: u32, x| (hash.rotate_left(5) ^ x.to_bits()).wrapping_mul(0x9e37_79b1))
}

fn print(name: &str, mut times: Vec<f64>, hash: u32) {
    quick_sort(&mut times, |a, b| a < b);
    println!("{name}: median {:.3} ms, minimum {:.3} ms, hash {hash:08x}", times[times.len() / 2], times[0]);
}

fn simulate(name: &str, mut settings: HairSettings, hulls: bool) -> Result<(), HairError> {
    settings.init()?;
    let mut compute_system = ComputeSystemCPU::default();
    hair_register_shaders(&mut compute_system);
    let shaders = HairShaders::new(&compute_system)?;
    let system = scene::system([16, 16, 16]);
    if hulls {
        add_hulls(&system);
    }
    let mut queue = compute_system.create_compute_queue()?;
    let groom = Arc::new(settings).init_compute(&compute_system)?;
    let mut hair = Hair::new(groom, RVec3::zero(), Quat::identity(), ObjectLayer(1));
    hair.init(&compute_system)?;
    let mut times = Vec::with_capacity(STEPS);
    for _ in 0..STEPS {
        let start = Instant::now();
        hair.update(1.0 / 60.0, Mat44::identity(), None, &system, &shaders, &compute_system, &mut *queue)?;
        queue.execute()?;
        queue.wait()?;
        times.push(1.0e3 * start.elapsed().as_secs_f64());
    }
    hair.read_back_gpu_state(&mut *queue)?;
    let render_hash = hash(hair.get_render_positions());
    print(name, times, hash(hair.get_positions()) ^ render_hash);
    Ok(())
}

fn main() -> Result<(), HairError> {
    simulate("a: 1000 strands", settings(1000), false)?;

    let mut grid = settings(1000);
    grid.grid_size = UVec4::new(32, 32, 32, 0);
    grid.materials[0].grid_velocity_factor = Gradient::constant(0.05);
    grid.materials[0].grid_density_force_factor = 0.1;
    simulate("b: with a grid", grid, false)?;

    let mut hulls = settings(1000);
    hulls.materials[0].enable_collision = true;
    simulate("c: with 4 hulls", hulls, true)?;

    let mut scalp = settings(5000);
    add_scalp(&mut scalp);
    let (mut times, mut last) = (Vec::new(), 0);
    for _ in 0..10 {
        let mut settings = scalp.clone();
        let start = Instant::now();
        settings.init()?;
        times.push(1.0e3 * start.elapsed().as_secs_f64());
        let positions: Vec<Float3> = settings.sim_vertices.iter().map(|v| v.position).collect();
        last = hash(&positions);
    }
    print("d: init, 5000 strands on a scalp", times, last);

    let mut render = settings(1000);
    add_render_vertices(&mut render, 100_000);
    simulate("e: 100000 render vertices", render, false)
}
