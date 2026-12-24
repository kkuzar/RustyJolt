// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Scenes from files that are wrong: an error, or a scene that can be used.

#[path = "common/pin.rs"]
mod pin;

use pin::{factory, restore, save, system};
use rustyjolt_math::{Quat, RVec3};
use rustyjolt_physics::soft_body::{SoftBodyCreationSettings, SoftBodySharedSettings};
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use std::sync::Arc;

/// All that a scene can do.
fn use_scene(mut scene: PhysicsScene) {
    let _ = scene.save_binary_state(&mut Vec::new(), true, true);
    scene.fix_invalid_scales();
    // As for every body: the body interface asserts that dampings and maximum velocities are not negative, and the broad phase that bounds are
    // not huge
    let is_small = |v: f32| v.abs() < 1.0e6;
    scene.bodies.retain(|body| {
        let numbers = [body.linear_damping, body.angular_damping, body.max_linear_velocity, body.max_angular_velocity];
        if numbers.iter().any(|&d| d < 0.0) {
            return false;
        }
        let Ok(shape) = body.get_shape() else { return true };
        let bounds = shape.get_local_bounds();
        (0..3).all(|i| is_small(bounds.min[i]) && is_small(bounds.max[i]) && body.position[i].abs() < 1.0e6)
    });
    // Numbers are checked at creation, but not their size
    scene.soft_bodies.retain(|soft_body| {
        let vertices = soft_body.settings.iter().flat_map(|s| &s.vertices);
        let mut coordinates = vertices.flat_map(|v| [v.position.x, v.position.y, v.position.z]);
        coordinates.all(is_small)
            && (0..3).all(|i| soft_body.position[i].abs() < 1.0e6)
            && is_small(soft_body.vertex_radius)
    });
    let system = system(8);
    let _ = scene.create_bodies(&system);
    // A body that was created is in the system, so its constraints have both bodies
    PhysicsScene::default().from_physics_system(&system).unwrap();
}

/// The scene of `pin` with a soft body.
fn scene() -> PhysicsScene {
    let mut scene = pin::scene();
    let shared = Arc::new(SoftBodySharedSettings::create_cube(2, 0.5).unwrap());
    let position = RVec3::new(4.0, 0.0, 0.0);
    scene.add_soft_body(SoftBodyCreationSettings::new(shared, position, Quat::identity(), ObjectLayer(1)));
    scene
}

/// Also a scene with shapes, which the binary state needs.
fn data() -> Vec<u8> {
    let mut scene = scene();
    let cube: Shape = BoxShape::new(rustyjolt_math::Vec3::one(), 0.05, None).unwrap().into();
    let position = RVec3::new(0.0, 5.0, 0.0);
    let body = BodyCreationSettings::new(cube, position, Quat::identity(), EMotionType::Kinematic, ObjectLayer(0));
    scene.add_body(body);
    save(&scene)
}

#[test]
fn truncated() {
    let data = data();
    for length in 0..data.len() {
        assert!(restore(&data[..length]).is_err(), "{length}");
    }
    use_scene(restore(&data).unwrap());
}

#[test]
fn changed_bytes() {
    let data = data();
    for at in 0..data.len() {
        for byte in [0, 1, 2, 0x3f, 0x7f, 0x80, 0xc0, 0xff, data[at] ^ 1, data[at].wrapping_add(1)] {
            let mut changed = data.clone();
            changed[at] = byte;
            if let Ok(scene) = restore(&changed) {
                use_scene(scene);
            }
        }
    }
}

/// Each word as a huge count, index or number, also NaN.
#[test]
fn huge_words() {
    let data = data();
    for at in 0..data.len() - 3 {
        for word in [u32::MAX, i32::MAX as u32, 0x7fc0_0000, 0x7f80_0000, 1 << 20] {
            let mut changed = data.clone();
            changed[at..at + 4].copy_from_slice(&word.to_le_bytes());
            if let Ok(scene) = restore(&changed) {
                use_scene(scene);
            }
        }
    }
}

#[test]
fn object_streams() {
    for stream_type in [EStreamType::Binary, EStreamType::Text] {
        let mut file = Vec::new();
        write_object(&scene(), stream_type, &mut file).unwrap();
        let read = |data: &[u8]| {
            if let Ok(scene) = read_object_complete::<PhysicsScene>(data, &factory()) {
                use_scene(Arc::unwrap_or_clone(scene));
            }
        };
        for at in 0..file.len() {
            read(&file[..at]);
            for byte in [0, b' ', b'0', b'1', b'9', 0x7f, 0xff, file[at] ^ 1] {
                let mut changed = file.clone();
                changed[at] = byte;
                read(&changed);
            }
        }
    }
}
