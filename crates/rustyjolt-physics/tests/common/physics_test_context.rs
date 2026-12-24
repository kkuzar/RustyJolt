// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `PhysicsTestContext.h`. The files in `tests/cpp` use it.
#![allow(dead_code)] // It has the functions for all tests of C++

#[path = "logging_contact_listener.rs"]
pub mod logging_contact_listener;

use crate::test_layers::{broad_phase_layers, layers};
use logging_contact_listener::LoggingContactListener;
use rustyjolt_core::{JobSystem, JobSystemThreadPool};
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::{Arc, Mutex};

/// The filters of `Layers.h`. Layer 7 is `MOVING2`: it moves but does not collide with `MOVING`.
struct Layers;

pub const MOVING2: ObjectLayer = ObjectLayer(7);
const BROAD_PHASE_MOVING2: BroadPhaseLayer = BroadPhaseLayer(2);
const BROAD_PHASE_UNUSED: BroadPhaseLayer = BroadPhaseLayer(4);

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        broad_phase_layers::NUM_LAYERS
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        match layer {
            layers::NON_MOVING => broad_phase_layers::NON_MOVING,
            layers::MOVING | layers::HQ_DEBRIS => broad_phase_layers::MOVING,
            MOVING2 => BROAD_PHASE_MOVING2,
            layers::LQ_DEBRIS => broad_phase_layers::LQ_DEBRIS,
            layers::SENSOR => broad_phase_layers::SENSOR,
            _ => BROAD_PHASE_UNUSED,
        }
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> bool {
        use broad_phase_layers::{MOVING, NON_MOVING, SENSOR};
        match layer1 {
            layers::NON_MOVING | layers::SENSOR => layer2 == MOVING,
            layers::MOVING | layers::HQ_DEBRIS => [NON_MOVING, MOVING, SENSOR].contains(&layer2),
            MOVING2 => [NON_MOVING, BROAD_PHASE_MOVING2, SENSOR].contains(&layer2),
            layers::LQ_DEBRIS => layer2 == NON_MOVING,
            _ => false,
        }
    }
}

impl ObjectLayerPairFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
        use layers::{HQ_DEBRIS, LQ_DEBRIS, MOVING, NON_MOVING, SENSOR};
        match layer1 {
            NON_MOVING => [MOVING, MOVING2, HQ_DEBRIS, LQ_DEBRIS].contains(&layer2),
            MOVING => [NON_MOVING, MOVING, HQ_DEBRIS, SENSOR].contains(&layer2),
            MOVING2 => [NON_MOVING, MOVING2, HQ_DEBRIS, SENSOR].contains(&layer2),
            HQ_DEBRIS => [NON_MOVING, MOVING, MOVING2].contains(&layer2),
            LQ_DEBRIS => layer2 == NON_MOVING,
            SENSOR => layer2 == MOVING || layer2 == MOVING2,
            _ => false,
        }
    }
}

pub struct PhysicsTestContext {
    pub system: PhysicsSystem,
    pub jobs: Arc<dyn JobSystem>,
    /// Its threads stop when it is dropped.
    _pool: JobSystemThreadPool,
    pub delta_time: f32,
    pub collision_steps: u32,
}

/// The default arguments of C++.
impl Default for PhysicsTestContext {
    fn default() -> Self {
        Self::new(1.0 / 60.0, 1)
    }
}

impl PhysicsTestContext {
    pub fn new(delta_time: f32, collision_steps: u32) -> Self {
        Self::with_limits(delta_time, collision_steps, 0, [1024, 4096, 1024])
    }

    /// `limits`: the maximum number of bodies, body pairs and contact constraints.
    pub fn with_limits(delta_time: f32, collision_steps: u32, worker_threads: usize, limits: [u32; 3]) -> Self {
        let layers = Arc::new(Layers);
        let settings = PhysicsSystemSettings {
            max_bodies: limits[0],
            num_body_mutexes: 0,
            max_body_pairs: limits[1],
            max_contact_constraints: limits[2],
            broad_phase_layer_interface: layers.clone(),
            object_vs_broad_phase_layer_filter: layers.clone(),
            object_layer_pair_filter: layers,
        };
        let pool = JobSystemThreadPool::new(Some(rustyjolt_testkit::workers(worker_threads))).unwrap();
        Self {
            system: PhysicsSystem::new(settings).unwrap(),
            jobs: pool.job_system(),
            _pool: pool,
            delta_time,
            collision_steps,
        }
    }

    /// Sets a new logging contact listener.
    pub fn listen(&self) -> Arc<LoggingContactListener> {
        let listener = Arc::new(LoggingContactListener::default());
        self.system.set_contact_listener(Some(listener.clone()));
        listener
    }

    pub fn read<R>(&self, id: BodyID, f: impl FnOnce(BodyRef) -> R) -> R {
        f(self.system.get_body_lock_interface().read(id).unwrap().body())
    }

    /// For the calls on a body that the body interface does with other effects.
    pub fn step(&self, id: BodyID, f: impl FnOnce(BodyStep)) {
        f(self.system.get_body_lock_interface().write(id).unwrap().body().as_step());
    }

    pub fn zero_gravity(&self) {
        self.system.set_gravity(Vec3::zero());
    }

    /// A floor whose top is at Y = 0.
    pub fn create_floor(&self) -> BodyID {
        let shape = BoxShape::new(Vec3::new(100.0, 1.0, 100.0), 0.0, None).unwrap();
        let position = RVec3::new(0.0, -1.0, 0.0);
        let settings =
            BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        self.create_body(&settings, EActivation::DontActivate)
    }

    pub fn create_body(&self, settings: &BodyCreationSettings, activation: EActivation) -> BodyID {
        self.system.get_body_interface().create_and_add_body(settings, activation).unwrap()
    }

    /// A body without damping.
    pub fn create_body_with_shape(
        &self,
        shape: impl Into<Shape>,
        position: RVec3,
        rotation: Quat,
        motion_type: EMotionType,
        motion_quality: EMotionQuality,
        layer: ObjectLayer,
        activation: EActivation,
    ) -> BodyID {
        let mut settings = BodyCreationSettings::new(shape, position, rotation, motion_type, layer);
        settings.motion_quality = motion_quality;
        settings.linear_damping = 0.0;
        settings.angular_damping = 0.0;
        settings.collision_group.group_id = 0;
        self.create_body(&settings, activation)
    }

    pub fn create_box(
        &self,
        position: RVec3,
        rotation: Quat,
        motion_type: EMotionType,
        motion_quality: EMotionQuality,
        layer: ObjectLayer,
        half_extent: Vec3,
        activation: EActivation,
    ) -> BodyID {
        let shape = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None).unwrap();
        self.create_body_with_shape(shape, position, rotation, motion_type, motion_quality, layer, activation)
    }

    pub fn create_sphere(
        &self,
        position: RVec3,
        radius: f32,
        motion_type: EMotionType,
        motion_quality: EMotionQuality,
        layer: ObjectLayer,
        activation: EActivation,
    ) -> BodyID {
        let (shape, rotation) = (SphereShape::new(radius, None).unwrap(), Quat::identity());
        self.create_body_with_shape(shape, position, rotation, motion_type, motion_quality, layer, activation)
    }

    /// `BodyID::INVALID` is `Body::sFixedToWorld`. Change the constraint with `PhysicsSystem::with_constraint_as`.
    pub fn create_constraint(
        &self,
        body1: BodyID,
        body2: BodyID,
        settings: &dyn TwoBodyConstraintSettings,
    ) -> ConstraintId {
        let constraint = self.system.get_body_interface().create_constraint(settings, body1, body2).unwrap();
        self.system.add_constraint(constraint)
    }

    pub fn simulate_no_delta_time(&self) -> EPhysicsUpdateError {
        self.system.update(0.0, self.collision_steps, &self.jobs)
    }

    pub fn simulate_single_step(&self) -> EPhysicsUpdateError {
        self.system.update(self.delta_time, self.collision_steps, &self.jobs)
    }

    /// Calls `pre_step_callback` before each update.
    pub fn simulate(&self, total_time: f32, mut pre_step_callback: impl FnMut()) -> EPhysicsUpdateError {
        let mut errors = EPhysicsUpdateError::NONE;
        for _ in 0..(total_time / self.delta_time).round() as u32 {
            pre_step_callback();
            errors |= self.simulate_single_step();
        }
        errors
    }

    pub fn get_step_delta_time(&self) -> f32 {
        self.delta_time / self.collision_steps as f32
    }

    /// The position after a constant acceleration, with the integration of the simulation.
    pub fn predict_position(&self, position: RVec3, velocity: Vec3, acceleration: Vec3, total_time: f32) -> RVec3 {
        let (mut position, mut velocity, delta_time) = (position, velocity, self.get_step_delta_time());
        for _ in 0..(total_time / delta_time).round() as u32 {
            velocity += acceleration * delta_time;
            position += velocity * delta_time;
        }
        position
    }

    /// The same for the rotation.
    pub fn predict_orientation(
        &self,
        rotation: Quat,
        angular_velocity: Vec3,
        angular_acceleration: Vec3,
        total_time: f32,
    ) -> Quat {
        let (mut rotation, mut velocity, delta_time) = (rotation, angular_velocity, self.get_step_delta_time());
        for _ in 0..(total_time / delta_time).round() as u32 {
            velocity += angular_acceleration * delta_time;
            let length = velocity.length();
            if length != 0.0 {
                rotation = Quat::rotation(velocity / length, length * delta_time) * rotation;
            }
        }
        rotation
    }
}

/// `LoggingBodyActivationListener.h`: `true` is an activation.
#[derive(Default)]
pub struct ActivationLog(Mutex<Vec<(bool, BodyID)>>);

impl ActivationLog {
    /// The calls since the last `take`.
    pub fn take(&self) -> Vec<(bool, BodyID)> {
        std::mem::take(&mut self.0.lock().unwrap())
    }
}

impl BodyActivationListener for ActivationLog {
    fn on_body_activated(&self, id: BodyID, _: u64) {
        self.0.lock().unwrap().push((true, id));
    }

    fn on_body_deactivated(&self, id: BodyID, _: u64) {
        self.0.lock().unwrap().push((false, id));
    }
}
