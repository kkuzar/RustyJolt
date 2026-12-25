// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The scenes of the tests for other languages, without the interface: prints the hash of each after 600 steps. These
//! judge the runs of all languages.

use rustyjolt::core::{JobSystemThreadPool, hash_bytes};
use rustyjolt::math::{Quat, RVec3, Vec3};
use rustyjolt::physics::*;
use std::sync::Arc;

/// A world with a floor of `floor_size`.
pub fn world(floor_size: f32) -> PhysicsSystem {
    let (still, moving) = (ObjectLayer(0), ObjectLayer(1));
    let mut layers = BroadPhaseLayerInterfaceTable::new(2, 2);
    layers.map_object_to_broad_phase_layer(moving, BroadPhaseLayer(1));
    let mut pairs = ObjectLayerPairFilterTable::new(2);
    pairs.enable_collision(still, moving);
    pairs.enable_collision(moving, moving);
    let filter = ObjectVsBroadPhaseLayerFilterTable::new(&layers, 2, &pairs, 2);
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 1024,
        num_body_mutexes: 0,
        max_body_pairs: 4096,
        max_contact_constraints: 4096,
        broad_phase_layer_interface: Arc::new(layers),
        object_vs_broad_phase_layer_filter: Arc::new(filter),
        object_layer_pair_filter: Arc::new(pairs),
    })
    .unwrap();
    let floor = BoxShape::new(Vec3::new(floor_size, 1.0, floor_size), 0.05, None).unwrap();
    let position = RVec3::new(0.0, -1.0, 0.0);
    let floor = BodyCreationSettings::new(floor, position, Quat::identity(), EMotionType::Static, still);
    system.get_body_interface().create_and_add_body(&floor, EActivation::DontActivate).unwrap();
    system
}

/// Adds a dynamic body.
pub fn add(system: &PhysicsSystem, shape: &Shape, position: RVec3) -> BodyID {
    let body =
        BodyCreationSettings::new(shape.clone(), position, Quat::identity(), EMotionType::Dynamic, ObjectLayer(1));
    system.get_body_interface().create_and_add_body(&body, EActivation::Activate).unwrap()
}

/// `HelloWorld` of Jolt: a sphere falls on a floor.
fn hello_world() -> PhysicsSystem {
    let system = world(100.0);
    let sphere = add(&system, &SphereShape::new(0.5, None).unwrap().into(), RVec3::new(0.0, 2.0, 0.0));
    system.get_body_interface().set_linear_velocity(sphere, Vec3::new(0.0, -5.0, 0.0));
    system
}

/// 250 bodies in a pile, so that several threads have work. One gets an impulse.
fn pile() -> PhysicsSystem {
    let system = world(50.0);
    let shapes: [Shape; 3] = [
        SphereShape::new(0.5, None).unwrap().into(),
        BoxShape::new(Vec3::new(0.5, 0.25, 0.375), 0.05, None).unwrap().into(),
        CapsuleShape::new(0.5, 0.25, None).unwrap().into(),
    ];
    let mut last = BodyID::INVALID;
    for i in 0..250 {
        let (x, y, z) = (i % 5, i / 25, i / 5 % 5);
        // A little to the side in each layer, so that the pile falls
        let position = RVec3::new(x as _, 1.0 + 1.5 * f32::from(y as u8) as rustyjolt::math::Real, z as _);
        let shift = 0.125 * f32::from((y % 3) as u8) as rustyjolt::math::Real;
        last = add(&system, &shapes[i % 3], position + RVec3::new(shift, 0.0, 0.0));
    }
    system.get_body_interface().add_impulse(last, Vec3::new(1000.0, 0.0, -500.0));
    system
}

/// The names of the scenes and the hashes.
pub fn hashes(num_threads: usize) -> [(&'static str, u64); 2] {
    let pool = JobSystemThreadPool::new(Some(num_threads - 1)).unwrap();
    let scenes: [(_, fn() -> PhysicsSystem); 2] = [("helloWorld", hello_world), ("pile", pile)];
    scenes.map(|(name, scene)| {
        let system = scene();
        system.optimize_broad_phase().unwrap();
        for _ in 0..600 {
            assert_eq!(system.update(1.0 / 60.0, 1, &pool.job_system()), EPhysicsUpdateError::NONE);
        }
        let mut state = StateRecorder::default();
        system.save_state(&mut state, EStateRecorderState::ALL, None).unwrap();
        (name, hash_bytes(state.get_data(), 0xcbf2_9ce4_8422_2325))
    })
}

/// The hash of the bytes of `World::active_bodies` for the pile after 100 steps. The upper half of the IDs is not in it,
/// because it is the number of a world.
pub fn hash_of_active_bodies(num_threads: usize) -> u64 {
    let pool = JobSystemThreadPool::new(Some(num_threads - 1)).unwrap();
    let system = pile();
    system.optimize_broad_phase().unwrap();
    for _ in 0..100 {
        assert_eq!(system.update(1.0 / 60.0, 1, &pool.job_system()), EPhysicsUpdateError::NONE);
    }
    let mut ids = system.get_active_bodies(EBodyType::RigidBody);
    rustyjolt::core::quick_sort(&mut ids, |a, b| a < b);
    let mut bytes = Vec::new();
    for id in ids {
        let lock = system.get_body_lock_interface().read(id).unwrap();
        let body = lock.body();
        bytes.extend(id.get_index_and_sequence_number().to_le_bytes());
        bytes.extend(3_u32.to_le_bytes()); // Active and in the world
        bytes.extend((0..3).flat_map(|i| body.get_position()[i].to_le_bytes()));
        let q = body.get_rotation();
        bytes.extend([q.get_x(), q.get_y(), q.get_z(), q.get_w()].into_iter().flat_map(f32::to_le_bytes));
        for v in [body.get_linear_velocity(), body.get_angular_velocity()] {
            bytes.extend((0..3).flat_map(|i| v[i].to_le_bytes()));
        }
    }
    hash_bytes(&bytes, 0xcbf2_9ce4_8422_2325)
}

#[allow(dead_code)] // The test also includes this file
fn main() {
    let all = hashes(1);
    assert_eq!(all, hashes(4));
    for (name, hash) in all {
        println!("{name}={hash}");
    }
    let bodies = hash_of_active_bodies(1);
    assert_eq!(bodies, hash_of_active_bodies(4));
    println!("activeBodies={bodies}");
}
