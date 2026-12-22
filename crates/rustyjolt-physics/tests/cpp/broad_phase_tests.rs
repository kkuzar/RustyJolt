// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `BroadPhaseTests.cpp`.

use super::common::{Approx, assert_approx};
use super::test_layers::{broad_phase_layers, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

type Collector = AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay>;

// CPP: BroadPhaseTests::TestBroadPhaseOptimize
#[test]
fn test_broad_phase_optimize() {
    let mut layer_interface = BroadPhaseLayerInterfaceTable::new(layers::NUM_LAYERS, broad_phase_layers::NUM_LAYERS);
    layer_interface.map_object_to_broad_phase_layer(layers::NON_MOVING, broad_phase_layers::NON_MOVING);

    // Create body manager
    let body_manager = BodyManager::new(1, 0, Arc::new(layer_interface));

    // Create quad tree
    let broad_phase = BroadPhaseQuadTree::new(&body_manager);

    // Create a box
    let settings = BodyCreationSettings::new(
        BoxShape::new(Vec3::one(), DEFAULT_CONVEX_RADIUS, None).unwrap(),
        RVec3::zero(),
        Quat::identity(),
        EMotionType::Static,
        layers::NON_MOVING,
    );
    let body = Body::new(&settings, &**body_manager.get_broad_phase_layer_interface()).unwrap();
    let id = body_manager.add_body(body).ok().unwrap();

    // Add it to the broadphase
    let add_state = broad_phase.add_bodies_prepare(&mut [id]).unwrap();
    broad_phase.add_bodies_finalize(&mut [id], add_state).unwrap();

    // Casts a ray down at this x and checks if it hits the box
    let check = |x: f32, is_hit: bool| {
        let mut collector = Collector::default();
        let ray = RayCast { origin: Vec3::new(x, 2.0, 0.0), direction: Vec3::new(0.0, -2.0, 0.0) };
        broad_phase.cast_ray(&ray, &mut collector, &(), &());
        assert_eq!(collector.hits.len(), usize::from(is_hit));
        if is_hit {
            assert_eq!(collector.hits[0].body_id, id);
            assert_approx!(collector.hits[0].fraction, 0.5);
        }
    };
    let move_to = |x: Real| {
        let mut lock = body_manager.body_lock_interface().write(id).unwrap();
        let position = RVec3::new(x, 0.0, 0.0);
        lock.body().set_position_and_rotation_internal(position, Quat::identity(), true);
        broad_phase.notify_bodies_aabb_changed(&mut [id], true);
    };

    // Test that we hit the box at its current location and not where we're going to move it to
    check(0.0, true);
    check(2.0, false);
    check(4.0, false);

    // Move the body
    move_to(2.0);

    // Test that we hit the box at its previous and current location
    check(0.0, true);
    check(2.0, true);
    check(4.0, false);

    // Optimize the broadphase
    broad_phase.optimize().unwrap();

    // Test that we hit the box only at the new location
    check(0.0, false);
    check(2.0, true);
    check(4.0, false);

    // Move the body again (so that for the next optimize we'll have to discard a tree)
    move_to(4.0);

    // Test that we hit the box at its previous and current location
    check(0.0, false);
    check(2.0, true);
    check(4.0, true);

    // Optimize the broadphase (this will internally have to discard a tree)
    broad_phase.optimize().unwrap();

    // Test that we hit the box only at the new location
    check(0.0, false);
    check(2.0, false);
    check(4.0, true);
}
