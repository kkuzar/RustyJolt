// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `HelloWorld` of Jolt: a sphere falls on a floor until it sleeps. A start for your own application.

use rustyjolt::core::JobSystemThreadPool;
use rustyjolt::math::{Quat, RVec3, Vec3};
use rustyjolt::physics::*;
use std::sync::Arc;

// Layer that objects can be in. You want at least one for moving and one for static bodies, but you can have more, for
// example for collision with high detail that only queries use.
const NON_MOVING: ObjectLayer = ObjectLayer(0);
const MOVING: ObjectLayer = ObjectLayer(1);

/// Says which layers collide. Each broad phase layer has its own tree, so that static bodies are not updated in each
/// step. Here it is the same as the object layer; with many object layers, let them share broad phase layers.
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

/// Both listeners are optional. The threads of the step call them.
struct Listener;

impl ContactListener for Listener {
    fn on_contact_validate(
        &self,
        _: StepContext,
        _: BodyRef,
        _: BodyRef,
        _: RVec3,
        _: &CollideShapeResult,
    ) -> ValidateResult {
        println!("Contact validate callback");
        ValidateResult::AcceptAllContactsForThisBodyPair
    }

    fn on_contact_added(&self, _: StepContext, _: BodyRef, _: BodyRef, _: &ContactManifold, _: &mut ContactSettings) {
        println!("A contact was added");
    }

    fn on_contact_persisted(
        &self,
        _: StepContext,
        _: BodyRef,
        _: BodyRef,
        _: &ContactManifold,
        _: &mut ContactSettings,
    ) {
        println!("A contact was persisted");
    }

    fn on_contact_removed(&self, _: StepContext, _: &SubShapeIDPair) {
        println!("A contact was removed");
    }
}

impl BodyActivationListener for Listener {
    fn on_body_activated(&self, _: BodyID, _: u64) {
        println!("A body got activated");
    }

    fn on_body_deactivated(&self, _: BodyID, _: u64) {
        println!("A body went to sleep");
    }
}

fn main() {
    // One thread less than the number of CPUs: the thread that calls `update` works too
    let pool = JobSystemThreadPool::new(None).unwrap();
    let jobs = pool.job_system();

    // These limits are low because this is a simple test. For a real project use something like 65536, 65536 and 10240.
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 1024,
        num_body_mutexes: 0, // The default
        max_body_pairs: 1024,
        max_contact_constraints: 1024,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(Layers),
        object_layer_pair_filter: Arc::new(Layers),
    })
    .unwrap();
    system.set_body_activation_listener(Some(Arc::new(Listener)));
    system.set_contact_listener(Some(Arc::new(Listener)));

    let bodies = system.get_body_interface();
    let shape = BoxShape::new(Vec3::new(100.0, 1.0, 100.0), DEFAULT_CONVEX_RADIUS, None).unwrap();
    let position = RVec3::new(0.0, -1.0, 0.0);
    let floor = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, NON_MOVING);
    let floor = bodies.create_and_add_body(&floor, EActivation::DontActivate).unwrap();

    let shape = SphereShape::new(0.5, None).unwrap();
    let position = RVec3::new(0.0, 2.0, 0.0);
    let sphere = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
    let sphere = bodies.create_and_add_body(&sphere, EActivation::Activate).unwrap();
    bodies.set_linear_velocity(sphere, Vec3::new(0.0, -5.0, 0.0));

    // Makes the collision detection faster after you add many bodies. It is slow, so do not call it in each step.
    system.optimize_broad_phase().unwrap();

    let mut step = 0;
    while bodies.is_active(sphere) {
        step += 1;
        assert!(step < 600, "The sphere does not go to sleep");
        let (p, v) = (bodies.get_center_of_mass_position(sphere), bodies.get_linear_velocity(sphere));
        println!("Step {step}: Position = ({}, {}, {}), Velocity = ({}, {}, {})", p[0], p[1], p[2], v[0], v[1], v[2]);
        // For a stable simulation, use one collision step for each 1/60 of a second
        assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
    }

    // It lies on the floor
    assert!((bodies.get_center_of_mass_position(sphere)[1] - 0.5).abs() < 0.05);

    for id in [sphere, floor] {
        bodies.remove_body(id);
        bodies.destroy_body(id);
    }
}
