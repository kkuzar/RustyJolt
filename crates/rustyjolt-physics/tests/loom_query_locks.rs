// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Model check of the locks between the queries and the updates of the broad phase.
#![cfg(loom)]

#[path = "../src/broad_phase/query_locks.rs"]
mod query_locks;

use query_locks::QueryLocks;
use rustyjolt_core::sync::{Arc, AtomicU32, Ordering::*, thread};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// Two updates with some new trees each. The nodes of a tree are not free while a query uses it.
fn check(new_trees: u32) {
    let mut builder = loom::model::Builder::new();
    builder.preemption_bound = Some(3);
    builder.check(move || {
        // The number of the current tree and of the first one that is not free
        let world = Arc::new((QueryLocks::new(new_trees), AtomicU32::new(0), AtomicU32::new(0)));
        let query = {
            let world = world.clone();
            thread::spawn(move || {
                let (locks, current, first) = &*world;
                let _lock = locks.read();
                let tree = current.load(Acquire);
                assert!(first.load(Acquire) <= tree, "a query uses a tree that is free");
                assert!(first.load(Acquire) <= tree, "a query uses a tree that is free");
            })
        };
        let (locks, current, first) = &*world;
        for update in 1..3 {
            for tree in (update - 1) * new_trees + 1..=update * new_trees {
                current.store(tree, Release);
                locks.switch();
            }
            locks.wait_for_old_queries();
            first.store(update * new_trees, Release);
        }
        query.join().unwrap();
    });
}

#[test]
fn updates_with_one_new_tree() {
    check(1);
}

/// As with two collision steps.
#[test]
fn updates_with_two_new_trees() {
    check(2);
}

/// A broad phase with one body, which each query must find, and another one that is not in it.
struct World {
    broad_phase: BroadPhaseQuadTree,
    context: physics_lock::PhysicsLockContext,
    ids: [BodyID; 2],
}

impl World {
    fn new() -> Arc<Self> {
        let layers = std::sync::Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1));
        let bodies = BodyManager::new(2, 1, layers.clone());
        let ids = [0.0, 10.0].map(|x| {
            let (shape, position) = (SphereShape::new(1.0, None).unwrap(), RVec3::new(x, 0.0, 0.0));
            let settings =
                BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, ObjectLayer(0));
            bodies.add_body(Body::new(&settings, &*layers).unwrap()).ok().unwrap()
        });
        let world = Self { broad_phase: BroadPhaseQuadTree::new(&bodies), context: bodies.lock_context(), ids };
        world.add(0);
        Arc::new(world)
    }

    fn add(&self, body: usize) {
        let ids = &mut [self.ids[body]];
        let state = self.broad_phase.add_bodies_prepare(ids).unwrap();
        self.broad_phase.add_bodies_finalize(ids, state).unwrap();
    }

    /// The new tree of an update. The nodes of the old one become free in the next `frame_sync`.
    fn update(&self) {
        let _lock = self.broad_phase.lock_modifications();
        self.broad_phase.update_finalize(self.broad_phase.update_prepare().unwrap());
    }

    fn query(&self) {
        let mut hits = AllHitCollisionCollector::<BodyID, CollisionCollectorTraitsCollideShape>::default();
        let bounds = AABox::new(Vec3::replicate(-0.1), Vec3::replicate(0.1));
        self.broad_phase.collide_aabox(&bounds, &mut hits, &(), &());
        assert_eq!(hits.hits, [self.ids[0]], "a query uses nodes that are free");
    }
}

fn check_world(f: impl Fn(Arc<World>) + Send + Sync + 'static) {
    let mut builder = loom::model::Builder::new();
    builder.preemption_bound = Some(2);
    builder.max_branches = 100_000;
    builder.check(move || f(World::new()));
}

/// A query in `PhysicsSystem::with_constraint` has the mark of a step, but no job runs it: an update of another thread does
/// not wait for its end, so it needs the lock.
#[test]
fn query_with_the_mark_of_a_step() {
    check_world(|world| {
        let query = {
            let world = world.clone();
            thread::spawn(move || {
                let _step_scope = world.context.enter_step();
                world.query();
            })
        };
        world.update();
        world.broad_phase.frame_sync();
        world.add(1); // Uses the free nodes
        query.join().unwrap();
    });
}

/// A query in a job has no lock. The nodes stay until the update has waited for its jobs.
#[test]
fn query_in_a_job() {
    check_world(|world| {
        let job = {
            let world = world.clone();
            thread::spawn(move || {
                let _step_scope = (world.context.enter_step(), world.context.enter_job());
                world.query();
            })
        };
        world.update();
        job.join().unwrap();
        world.broad_phase.frame_sync();
        world.add(1);
        world.query();
    });
}
