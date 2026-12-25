// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! As `scene_hashes`: a cloth falls on a sphere. Also a flag that comes loose, a ball with a pressure, a cube of jelly, a
//! rope and a tetrahedron. All values are other ones than the default values in one of the bodies.

#[path = "scene_hashes.rs"]
#[allow(dead_code)]
mod scene_hashes;

use rustyjolt::core::{JobSystemThreadPool, hash_bytes};
use rustyjolt::math::{Float3, Quat, RVec3, Vec3, degrees_to_radians};
use rustyjolt::physics::soft_body::{Face, *};
use rustyjolt::physics::*;
use scene_hashes::world;
use std::sync::Arc;

const SEED: u64 = 0xcbf2_9ce4_8422_2325;

/// A square of `n * n` vertices in the plane of X and Z. The masses are for the first vertex and for the others.
fn grid(n: u8, spacing: f32, first_mass: f32, mass: f32) -> SoftBodySharedSettings {
    let mut settings = SoftBodySharedSettings::default();
    let place = |i: u8| spacing * (f32::from(i) - 0.5 * f32::from(n - 1));
    for z in 0..n {
        for x in 0..n {
            settings.vertices.push(vertex(place(x), 0.0, place(z), if x + z == 0 { first_mass } else { mass }));
        }
    }
    let n = u32::from(n);
    for z in 0..n - 1 {
        for x in 0..n - 1 {
            let i = z * n + x;
            settings.faces.extend([Face::new(i, i + n, i + n + 1, 0), Face::new(i, i + n + 1, i + 1, 0)]);
        }
    }
    settings
}

fn vertex(x: f32, y: f32, z: f32, mass: f32) -> SoftBodySharedSettingsVertex {
    let inv_mass = if mass == 0.0 { 0.0 } else { 1.0 / mass };
    SoftBodySharedSettingsVertex::new(Float3::new(x, y, z), Float3::new(0.0, 0.0, 0.0), inv_mass)
}

fn create(
    settings: &mut SoftBodySharedSettings,
    constraints: Option<(VertexAttributes, EBendType)>,
    position: [f32; 3],
) -> SoftBodyCreationSettings {
    if let Some((attributes, bend_type)) = constraints {
        settings.create_constraints(&[attributes], bend_type, degrees_to_radians(8.0)).unwrap();
    }
    settings.calculate_edge_lengths().unwrap();
    settings.calculate_volume_constraint_volumes().unwrap();
    settings.optimize().unwrap();
    let position = RVec3::zero() + Vec3::new(position[0], position[1], position[2]);
    SoftBodyCreationSettings::new(Arc::new(settings.clone()), position, Quat::identity(), ObjectLayer(1))
}

/// The names and the hashes: of the world after 300 steps, and of the vertices after each 10 steps.
pub fn hashes(num_threads: usize) -> [(&'static str, u64); 2] {
    let pool = JobSystemThreadPool::new(Some(num_threads - 1)).unwrap();
    let system = world(50.0);
    let bodies = system.get_body_interface();
    let sphere = SphereShape::new(1.0, None).unwrap();
    let place = RVec3::new(0.0, 1.0, 0.0);
    let sphere = BodyCreationSettings::new(sphere, place, Quat::identity(), EMotionType::Static, ObjectLayer(0));
    bodies.create_and_add_body(&sphere, EActivation::DontActivate).unwrap();

    let attributes = VertexAttributes::new(1.0e-5, 1.0e-4, 1.0e-3, ELRAType::None, 1.0);
    let mut cloth =
        create(&mut grid(25, 0.125, 0.125, 0.125), Some((attributes, EBendType::Distance)), [0.0, 2.5, 0.0]);
    (cloth.vertex_radius, cloth.friction, cloth.linear_damping) = (0.03, 0.5, 0.25);
    let attributes = VertexAttributes::new(2.0e-4, 1.0e-4, 1.0e-3, ELRAType::GeodesicDistance, 1.0625);
    let mut flag = create(&mut grid(10, 0.25, 0.0, 0.25), Some((attributes, EBendType::Dihedral)), [6.0, 4.0, 0.0]);
    flag.rotation = Quat::new(0.6, 0.0, 0.0, 0.8);
    (flag.allow_sleeping, flag.user_data) = (false, 7);

    // A cube with the front of its faces outside, which gets round
    let mut ball = SoftBodySharedSettings::default();
    for i in 0..8_u8 {
        let [x, y, z] = [i & 1, i >> 1 & 1, i >> 2].map(|bit| f32::from(bit) - 0.5);
        ball.vertices.push(vertex(x, y, z, 1.0));
    }
    let squares = [[0, 4, 6, 2], [1, 3, 7, 5], [0, 1, 5, 4], [2, 6, 7, 3], [0, 2, 3, 1], [4, 5, 7, 6]];
    ball.faces = squares.iter().flat_map(|&[a, b, c, d]| [Face::new(a, b, c, 0), Face::new(a, c, d, 0)]).collect();
    let attributes = VertexAttributes::new(1.0e-4, 1.0e-4, 0.0, ELRAType::None, 1.0);
    let mut ball = create(&mut ball, Some((attributes, EBendType::None)), [-5.0, 2.0, 0.0]);
    (ball.pressure, ball.restitution, ball.num_iterations) = (250.0, 0.5, 8);

    let place = RVec3::zero() + Vec3::new(-5.0, 4.0, 0.25);
    let jelly = Arc::new(SoftBodySharedSettings::create_cube(4, 0.25).unwrap());
    let mut jelly = SoftBodyCreationSettings::new(jelly, place, Quat::identity(), ObjectLayer(1));
    (jelly.gravity_factor, jelly.faces_double_sided) = (1.25, true);

    let mut rope = SoftBodySharedSettings::default();
    for i in 0..12_u8 {
        rope.vertices.push(vertex(0.25 * f32::from(i), 0.0, 0.0, if i == 0 { 0.0 } else { 0.5 }));
    }
    rope.edge_constraints = (0..11).map(|i| Edge::new(i, i + 1, 1.0e-5)).collect();
    let rope = create(&mut rope, None, [0.0, 4.0, 5.0]);

    let mut tetrahedron = SoftBodySharedSettings::default();
    tetrahedron.vertices = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        .map(|[x, y, z]| vertex(x, y, z, 1.0))
        .into();
    tetrahedron.edge_constraints = [[0, 1], [0, 2], [0, 3]].map(|[a, b]| Edge::new(a, b, 1.0e-3)).into();
    tetrahedron.volume_constraints = vec![Volume::new(0, 1, 2, 3, 1.0e-4)];
    let tetrahedron = create(&mut tetrahedron, None, [-10.0, 2.0, 0.0]);

    let ids = [cloth, flag, ball, jelly, rope, tetrahedron].map(|body| {
        let id = bodies.create_soft_body(&body).unwrap();
        bodies.add_body(id, EActivation::Activate).unwrap();
        id
    });
    system.optimize_broad_phase().unwrap();

    let mut bytes = Vec::new();
    for step in 0..300 {
        if step == 100 {
            let mut lock = system.get_body_lock_interface().write(ids[1]).unwrap();
            let mut body = lock.body();
            body.get_soft_body_mut().unwrap().get_vertices_mut().iter_mut().for_each(|v| v.inv_mass = 4.0);
            body.calculate_soft_body_mass_and_inertia();
            drop(lock);
            bodies.activate_body(ids[1]);
        }
        if step == 150 {
            let mut lock = system.get_body_lock_interface().write(ids[0]).unwrap();
            let mut body = lock.body();
            let up = Vec3::new(0.0, 4.0, 0.0);
            body.get_soft_body_mut().unwrap().get_vertices_mut().iter_mut().for_each(|v| v.velocity += up);
            drop(lock);
            bodies.activate_body(ids[0]);
        }
        if step == 200 {
            let mut lock = system.get_body_lock_interface().write(ids[2]).unwrap();
            lock.body().get_soft_body_mut().unwrap().set_pressure(100.0);
            drop(lock);
            bodies.activate_body(ids[2]);
        }
        assert_eq!(system.update(1.0 / 60.0, 1, &pool.job_system()), EPhysicsUpdateError::NONE);
        if step % 10 == 9 {
            for id in ids {
                let body = system.get_body_lock_interface().read(id).unwrap().body().get_soft_body().unwrap();
                let numbers = body.get_vertices().iter().flat_map(|v| [v.position, v.velocity]);
                bytes.extend(numbers.flat_map(|v| [v[0], v[1], v[2]]).flat_map(f32::to_le_bytes));
            }
        }
    }
    let mut state = StateRecorder::default();
    system.save_state(&mut state, EStateRecorderState::ALL, None).unwrap();
    [("softBodies", hash_bytes(state.get_data(), SEED)), ("vertices", hash_bytes(&bytes, SEED))]
}

#[allow(dead_code)] // The test also includes this file
fn main() {
    let all = hashes(1);
    assert_eq!(all, hashes(4));
    for (name, hash) in all {
        println!("{name}={hash}");
    }
}
