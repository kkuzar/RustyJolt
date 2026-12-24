// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Model checks of the quad tree:
//! `RUSTFLAGS="--cfg loom" cargo test --profile loom -p rustyjolt-physics --test 'loom*'`
#![cfg(loom)]

use loom::{model::Builder, thread};
use rustyjolt_core::sync::Arc;
use rustyjolt_geometry::AABox;
use rustyjolt_math::Vec3;
use rustyjolt_physics::*;
use std::collections::BTreeSet;

/// Runs `f` with every order of the threads that takes a running thread off the CPU at most `preemptions` times.
fn check(preemptions: usize, f: impl Fn() + Sync + Send + 'static) {
    let mut builder = Builder::new();
    builder.preemption_bound = Some(preemptions);
    builder.max_branches = 100_000;
    builder.check(f);
}

struct World {
    arrays: BodyArrays,
    tracking: Vec<Tracking>,
    tree: QuadTree,
    allocator: std::sync::Arc<QuadTreeAllocator>,
}

fn id(index: u32) -> BodyID {
    BodyID::new(index)
}

/// From `min` to `max` on all axes.
fn cube(min: f32, max: f32) -> AABox {
    AABox::new(Vec3::replicate(min), Vec3::replicate(max))
}

const ALL: AABox = AABox::new(Vec3::replicate(-1000.0), Vec3::replicate(1000.0));

impl World {
    /// Body `i` is a cube of size 1 at `places[i]`. No body is in the tree.
    fn new(places: &[f32]) -> Arc<Self> {
        let arrays = BodyArrays::new(places.len() as u32);
        let tracking: Vec<_> = places.iter().map(|_| Tracking::default()).collect();
        for (i, &place) in places.iter().enumerate() {
            arrays.set_bounds(i as u32, &cube(place, place + 1.0));
            tracking[i].set_layers(BroadPhaseLayer(0), ObjectLayer(0));
        }
        let allocator = std::sync::Arc::new(QuadTree::new_allocator(places.len() as u32));
        Arc::new(Self { arrays, tracking, tree: QuadTree::new(allocator.clone()), allocator })
    }

    fn prepare(&self, bodies: &[u32]) -> QuadTreeAddState {
        let mut ids: Vec<_> = bodies.iter().map(|&i| id(i)).collect();
        self.tree.add_bodies_prepare(&self.arrays, &self.tracking, &mut ids).unwrap()
    }

    fn add(&self, bodies: &[u32]) {
        self.tree.add_bodies_finalize(&self.tracking, bodies.len() as u32, self.prepare(bodies)).unwrap();
    }

    fn remove(&self, body: u32) {
        self.tree.remove_bodies(&self.tracking, &[id(body)]);
    }

    fn change(&self, body: u32, bounds: AABox) {
        self.arrays.set_bounds(body, &bounds);
        self.tree.notify_bodies_aabb_changed(&self.arrays, &self.tracking, &[id(body)]);
    }

    fn query(&self, bounds: AABox) -> BTreeSet<u32> {
        let mut hits = AllHitCollisionCollector::<BodyID, CollisionCollectorTraitsCollideShape>::default();
        self.tree.collide_aabox(&bounds, &mut hits, &(), &self.tracking);
        let found: BTreeSet<_> = hits.hits.iter().map(|id| id.get_index()).collect();
        assert_eq!(found.len(), hits.hits.len(), "a body was found twice");
        found
    }

    fn assert_found(&self, bounds: AABox, expected: &[u32]) {
        assert_eq!(self.query(bounds), expected.iter().copied().collect());
    }
}

fn spawn(world: &Arc<World>, f: impl FnOnce(&World) + 'static) -> thread::JoinHandle<()> {
    let world = world.clone();
    thread::spawn(move || f(&world))
}

/// One free place in the root and two threads: one takes the place, the other makes a new root.
#[test]
fn add_and_add() {
    check(3, || {
        let world = World::new(&[0.0, 10.0, 20.0, 30.0, 40.0]);
        (0..3).for_each(|i| world.add(&[i]));
        let thread = spawn(&world, |world| world.add(&[3]));
        world.add(&[4]);
        thread.join().unwrap();
        world.assert_found(ALL, &[0, 1, 2, 3, 4]);
        // Where the bodies are is known too
        (0..5).for_each(|i| world.remove(i));
        world.assert_found(ALL, &[]);
        assert!(!world.tree.has_bodies());
    });
}

/// A full root and two threads: both make a new root, and one of them must try again.
#[test]
fn new_root_and_new_root() {
    check(3, || {
        let world = World::new(&[0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 51.0]);
        (0..4).for_each(|i| world.add(&[i]));
        let thread = spawn(&world, |world| world.add(&[4]));
        world.add(&[5, 6]);
        thread.join().unwrap();
        world.assert_found(ALL, &[0, 1, 2, 3, 4, 5, 6]);
        world.assert_found(cube(40.2, 40.4), &[4]);
        world.change(6, cube(-60.0, 52.0));
        world.assert_found(cube(-59.0, -58.0), &[6]);
        // The thread that must try again gives its node back
        assert_eq!(world.allocator.num_used() as usize, world.tree.dump().len());
    });
}

/// A new root takes a node that had a parent before: `remove` must not see this old parent.
#[test]
fn remove_and_new_root_from_used_node() {
    check(3, || {
        let world = World::new(&[0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 90.0]);
        world.add(&[0, 1, 2, 3]);
        let state = world.tree.update_prepare(&world.arrays, &world.tracking, false).unwrap();
        world.tree.update_finalize(&world.arrays, &world.tracking, state);
        world.tree.discard_old_tree();
        // Of these two nodes, `pending` has the one that was the parent
        world.tree.add_bodies_abort(&world.tracking, world.prepare(&[5, 6, 7, 8, 9]));
        let pending = world.prepare(&[5, 6]);
        let thread = spawn(&world, |world| world.add(&[4]));
        world.remove(0);
        thread.join().unwrap();
        world.tree.add_bodies_finalize(&world.tracking, 2, pending).unwrap();
        // All nodes are marked as changed, but not the new one of bodies 5 and 6
        let nodes = world.tree.dump();
        assert_eq!(nodes.iter().filter(|node| node[2] == 0).count(), 1, "{nodes:?}");
    });
}

/// A query while a node with bodies is added finds all or some of them, but no wrong ID and no half of a box.
#[test]
fn query_during_add() {
    check(3, || {
        let world = World::new(&[10.0, 20.0]);
        let thread = spawn(&world, |world| world.add(&[0, 1]));
        let found = world.query(cube(10.2, 10.4));
        assert!(found.is_empty() || found == [0].into(), "{found:?}");
        thread.join().unwrap();
        world.assert_found(cube(10.2, 10.4), &[0]);
    });
}

/// A place goes from a body to a used node while a query looks at it.
#[test]
fn query_during_reuse() {
    check(2, || {
        let world = World::new(&[10.0, 10.0, 20.0, 10.0, 10.0]);
        world.add(&[0]);
        // Leaves bodies 3 and 4 in the node that is used next
        world.tree.add_bodies_abort(&world.tracking, world.prepare(&[3, 4]));
        let thread = spawn(&world, |world| {
            world.remove(0);
            world.add(&[1, 2]);
        });
        let found = world.query(cube(10.2, 10.4));
        assert!(found.is_empty() || found == [0].into() || found == [1].into(), "{found:?}");
        thread.join().unwrap();
        world.assert_found(ALL, &[1, 2]);
    });
}

/// One thread frees a place and another takes it: the new box must not become empty.
/// A `debug_assert` in `try_insert_leaf` tests the memory orderings.
#[test]
fn remove_and_add() {
    check(3, || {
        let world = World::new(&[0.0, 10.0, 20.0, 30.0, 40.0]);
        (0..4).for_each(|i| world.add(&[i]));
        let thread = spawn(&world, |world| world.remove(2));
        world.add(&[4]);
        thread.join().unwrap();
        world.assert_found(ALL, &[0, 1, 3, 4]);
        world.assert_found(cube(40.2, 40.4), &[4]);
    });
}

/// Bodies 0 to 3 are in one node, 2 levels below the root. The boxes of 0 and 1 are in the same atomics.
fn deep() -> Arc<World> {
    let world = World::new(&[0.0, 2.0, 4.0, 6.0, 40.0, 100.0, 102.0, -200.0, -300.0, -400.0, -500.0]);
    world.add(&[0, 1, 2, 3, 4, 5, 6]);
    world
}

/// Two bodies grow: when both calls have ended, both new boxes are found from the root.
/// Also correct with 2 preemptions, but that takes minutes: too long for CI.
#[test]
fn change_and_change() {
    check(1, || {
        let world = deep();
        let thread = spawn(&world, |world| world.change(0, cube(0.0, 500.0)));
        world.change(1, cube(2.0, 300.0));
        thread.join().unwrap();
        world.assert_found(cube(250.0, 251.0), &[0, 1]);
        world.assert_found(cube(450.0, 451.0), &[0]);
    });
}

/// The empty box of one body does not undo the larger box of the other one in the same atomics.
#[test]
fn change_and_remove() {
    check(2, || {
        let world = deep();
        let thread = spawn(&world, |world| world.remove(0));
        world.change(1, cube(-50.0, 300.0));
        thread.join().unwrap();
        world.assert_found(cube(250.0, 251.0), &[1]);
        world.assert_found(cube(-40.0, 1.0), &[1]);
    });
}

/// A query while a body grows, as in a callback of a step: it does not lose the body where it was before, nor its
/// neighbour in the same atomics. The tree has one node, because loom tries every old value of every atomic that a query
/// reads: with a deeper tree it takes more than 10 minutes.
#[test]
fn query_during_change() {
    // One preemption puts the query at each point in the change. With 2, the search of a deeper tree did not end in an hour
    check(1, || {
        let world = World::new(&[10.0, 12.0]);
        world.add(&[0, 1]);
        let thread = spawn(&world, |world| world.change(0, cube(-5.0, 300.0)));
        let found = world.query(cube(10.2, 12.4));
        assert!(found == [0, 1].into(), "a body is lost: {found:?}");
        thread.join().unwrap();
        world.assert_found(cube(250.0, 251.0), &[0]);
    });
}

/// A body grows while another thread puts a new root above it. The body is found from the root at once.
#[test]
fn change_and_new_root() {
    check(2, || {
        let world = deep();
        (7..10).for_each(|i| world.add(&[i]));
        let thread = spawn(&world, |world| world.add(&[10]));
        world.change(1, cube(2.0, 300.0));
        world.assert_found(cube(250.0, 251.0), &[1]);
        thread.join().unwrap();
        world.assert_found(cube(250.0, 251.0), &[1]);
        world.assert_found(cube(-499.8, -499.6), &[10]);
    });
}

/// Not guaranteed, also not in C++: a thread finds its own larger box while another thread still walks up from the same
/// node. The other thread has changed the box in the middle and not yet the one in the root.
#[test]
#[should_panic(expected = "own box not found")]
fn change_is_not_visible_at_once() {
    check(2, || {
        let world = deep();
        let thread = spawn(&world, |world| {
            world.change(1, cube(2.0, 300.0));
            assert!(world.query(cube(250.0, 251.0)).contains(&1), "own box not found");
        });
        world.change(0, cube(0.0, 500.0));
        thread.join().unwrap();
    });
}

/// A query during the change to a new tree sees the old or the new one, both complete.
#[test]
fn query_during_update() {
    check(3, || {
        let world = World::new(&[0.0, 10.0]);
        world.add(&[0]);
        world.add(&[1]);
        let thread = spawn(&world, |world| world.assert_found(ALL, &[0, 1]));
        let state = world.tree.update_prepare(&world.arrays, &world.tracking, true).unwrap();
        world.tree.update_finalize(&world.arrays, &world.tracking, state);
        thread.join().unwrap();
        world.tree.discard_old_tree();
        world.assert_found(ALL, &[0, 1]);
    });
}
