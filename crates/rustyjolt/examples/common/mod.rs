// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the examples share: a world with a floor, and its steps. `hello_world.rs` explains these parts.

use rustyjolt::core::{JobSystem, JobSystemThreadPool};
use rustyjolt::math::{Quat, RVec3, Vec3};
use rustyjolt::physics::*;
use std::sync::Arc;

const NON_MOVING: ObjectLayer = ObjectLayer(0);
pub const MOVING: ObjectLayer = ObjectLayer(1);
pub const DELTA_TIME: f32 = 1.0 / 60.0;

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        2
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(layer.0 as u8)
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> bool {
        layer1 == MOVING || layer2 == BroadPhaseLayer(1)
    }
}

impl ObjectLayerPairFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
        layer1 == MOVING || layer2 == MOVING
    }
}

pub struct World {
    pub system: PhysicsSystem,
    jobs: Arc<dyn JobSystem>,
    _pool: JobSystemThreadPool,
}

impl World {
    /// A world with a floor at height 0.
    pub fn new() -> Self {
        let system = PhysicsSystem::new(PhysicsSystemSettings {
            max_bodies: 1024,
            num_body_mutexes: 0,
            max_body_pairs: 1024,
            max_contact_constraints: 1024,
            broad_phase_layer_interface: Arc::new(Layers),
            object_vs_broad_phase_layer_filter: Arc::new(Layers),
            object_layer_pair_filter: Arc::new(Layers),
        })
        .unwrap();
        let pool = JobSystemThreadPool::new(None).unwrap();
        let world = Self { system, jobs: pool.job_system(), _pool: pool };
        world.add_box(Vec3::new(100.0, 1.0, 100.0), RVec3::new(0.0, -1.0, 0.0));
        world
    }

    /// Adds a box that does not move.
    pub fn add_box(&self, half_extent: Vec3, position: RVec3) {
        let shape = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None).unwrap();
        self.add(&BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING));
    }

    pub fn add(&self, settings: &BodyCreationSettings) -> BodyID {
        self.system.get_body_interface().create_and_add_body(settings, EActivation::Activate).unwrap()
    }

    pub fn step(&self) {
        assert_eq!(self.system.update(DELTA_TIME, 1, &self.jobs), EPhysicsUpdateError::NONE);
    }
}
