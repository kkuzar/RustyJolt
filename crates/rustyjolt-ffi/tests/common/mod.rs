// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the tests of constraints and vehicles share.

#![allow(dead_code)]

use rustyjolt_ffi::*;
use std::sync::Arc;

pub const ONE: Quat = Quat { x: 0.0, y: 0.0, z: 0.0, w: 1.0 };
pub const X: Vec3 = Vec3 { x: 1.0, y: 0.0, z: 0.0 };
pub const Y: Vec3 = Vec3 { x: 0.0, y: 1.0, z: 0.0 };
pub const Z: Vec3 = Vec3 { x: 0.0, y: 0.0, z: 1.0 };

pub fn vec3(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3 { x, y, z }
}

pub fn point(x: f64, y: f64, z: f64) -> RVec3 {
    RVec3 { x, y, z }
}

pub fn world(num_threads: u32) -> World {
    World::new(WorldSettings {
        broad_phase_layers: vec![0, 1],
        colliding_layers: vec![LayerPair { layer1: 0, layer2: 1 }, LayerPair { layer1: 1, layer2: 1 }],
        num_threads,
        max_bodies: 1024,
        max_body_pairs: 4096,
        max_contact_constraints: 4096,
        persisted_events: false,
    })
    .unwrap()
}

/// A body that is not in the world.
pub fn create(world: &World, shape: Shape, motion_type: MotionType, position: RVec3) -> u64 {
    world.create_body(settings(Arc::new(shape), motion_type, position)).unwrap()
}

pub fn settings(shape: Arc<Shape>, motion_type: MotionType, position: RVec3) -> BodySettings {
    BodySettings {
        shape,
        motion_type,
        object_layer: u16::from(motion_type != MotionType::Static),
        position,
        rotation: ONE,
        linear_velocity: Vec3::default(),
        angular_velocity: Vec3::default(),
        friction: 0.2,
        restitution: 0.0,
        gravity_factor: 1.0,
        is_sensor: false,
        allow_sleeping: true,
        user_data: 0,
        collision_group: None,
        mass: None,
        linear_damping: 0.05,
        angular_damping: 0.05,
        freedom: Freedom::default(),
        linear_cast: false,
        enhanced_internal_edge_removal: false,
    }
}

pub fn run(world: &World, num_steps: usize) {
    for _ in 0..num_steps {
        world.step(1.0 / 60.0, 1).unwrap();
    }
}

pub fn join(kind: ConstraintKind, body1: Option<u64>, body2: Option<u64>) -> ConstraintSettings {
    ConstraintSettings {
        kind,
        body1,
        body2,
        is_local: false,
        is_enabled: true,
        priority: 0,
        num_velocity_steps: 0,
        num_position_steps: 0,
    }
}
