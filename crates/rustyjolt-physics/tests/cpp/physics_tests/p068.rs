// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::test_layers::layers;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// All layers in one.
struct OneLayer;

impl BroadPhaseLayerInterface for OneLayer {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

/// The parts of a physics system, because the test calls `find_colliding_pairs`. C++ also counts its messages "Stack
/// full", which do not exist here.
// CPP: PhysicsTests::TestAddSingleBodies
#[test]
fn add_single_bodies() {
    const MAX_BODIES: usize = 128;
    let manager = BodyManager::new(1024, 0, Arc::new(OneLayer));
    let broad_phase = BroadPhaseQuadTree::new(&manager);
    let bodies = BodyInterface::new(&manager, &broad_phase);

    // Add single bodies in a way that makes an inefficient broad phase
    let sphere = Shape::from(SphereShape::new(1.0, None).unwrap());
    let position = RVec3::zero();
    let settings = BodyCreationSettings::new(sphere, position, Quat::identity(), EMotionType::Dynamic, layers::MOVING);
    let add = || bodies.create_and_add_body(&settings, EActivation::Activate).unwrap();
    add(); // Leave this body
    for repeat in 0..10 {
        let ids: Vec<_> = (0..MAX_BODIES - 1).map(|_| add()).collect();
        // In all but the last iteration, remove the bodies again
        if repeat < 9 {
            for id in ids {
                bodies.deactivate_body(id);
                bodies.remove_body(id);
                bodies.destroy_body(id);
            }
        }
    }

    // Cast a ray
    let mut ray_collector = AllHitCollisionCollector::default();
    let ray = RRayCast { origin: RVec3::new(-2.0, 0.0, 0.0), direction: Vec3::new(2.0, 0.0, 0.0) };
    let query = NarrowPhaseQuery::new(&manager, &broad_phase);
    let filter = ShapeFilterArg::default();
    query.cast_ray_all(&ray, &RayCastSettings::default(), &mut ray_collector, &(), &(), &(), filter);

    // Find colliding pairs
    let mut active_bodies = manager.active_bodies().get_active_bodies(EBodyType::RigidBody);
    let mut body_pair_collector = AllHitCollisionCollector::default();
    let lock = manager.lock_all_bodies();
    broad_phase.find_colliding_pairs(lock.bodies(), &mut active_bodies, 0.0, &(), &(), &mut body_pair_collector);

    // We hit all bodies
    assert_eq!(ray_collector.hits.len(), MAX_BODIES);
    assert_eq!(body_pair_collector.hits.len(), MAX_BODIES * (MAX_BODIES - 1) / 2);
}
