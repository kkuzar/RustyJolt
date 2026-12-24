// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Many threads change and search one quad tree. `loom_quad_tree.rs` checks the memory orderings.
#![cfg(not(loom))]

use rustyjolt_geometry::AABox;
use rustyjolt_math::Vec3;
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;
use std::ops::Range;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering::*};
use std::sync::{Arc, Barrier, RwLock};
use std::thread;

const THREADS: u32 = 8;
const PER_THREAD: u32 = 64;
const BODIES: u32 = THREADS * PER_THREAD;
const ALL: AABox = AABox::new(Vec3::replicate(-1.0e6), Vec3::replicate(1.0e6));

type Hits = AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape>;

fn id(index: u32) -> BodyID {
    BodyID::with_sequence_number(index, 1)
}

struct World {
    arrays: BodyArrays,
    tracking: Vec<Tracking>,
    tree: QuadTree,
}

impl World {
    fn new() -> Self {
        let world = Self {
            arrays: BodyArrays::new(BODIES),
            tracking: (0..BODIES).map(|_| Tracking::default()).collect(),
            // Many nodes, because threads add single bodies for a long time without an update
            tree: QuadTree::new(Arc::new(QuadTree::new_allocator(100 * BODIES))),
        };
        for (i, tracking) in (0..).zip(&world.tracking) {
            world.arrays.set_layers(i, ObjectLayer(0), BroadPhaseLayer(0));
            tracking.set_layers(BroadPhaseLayer(0), ObjectLayer(0));
        }
        world
    }

    fn query(&self, bounds: &AABox) -> Vec<BodyID> {
        let mut hits = Hits::default();
        self.tree.collide_aabox(bounds, &mut hits, &(), &self.tracking);
        hits.hits
    }

    fn add(&self, ids: &mut [BodyID]) {
        let state = self.tree.add_bodies_prepare(&self.arrays, &self.tracking, ids).unwrap();
        self.tree.add_bodies_finalize(&self.tracking, ids.len() as u32, state).unwrap();
    }

    fn change(&self, id: BodyID, bounds: &AABox) {
        self.arrays.set_bounds(id.get_index(), bounds);
        self.tree.notify_bodies_aabb_changed(&self.arrays, &self.tracking, &[id]);
    }

    /// Also checks the whole tree, in a debug build.
    fn update(&self, full_rebuild: bool) {
        let state = self.tree.update_prepare(&self.arrays, &self.tracking, full_rebuild).unwrap();
        self.tree.update_finalize(&self.arrays, &self.tracking, state);
    }
}

fn random_box(random: &mut Random) -> AABox {
    let center = Vec3::new(random.range(-500.0, 500.0), random.range(-50.0, 50.0), random.range(-500.0, 500.0));
    AABox::from_center_and_radius(center, random.range(0.1, 2.0))
}

fn parallel(f: impl Fn(u32, Range<u32>) + Sync) {
    let barrier = Barrier::new(THREADS as usize);
    thread::scope(|s| {
        for t in 0..THREADS {
            let (f, barrier) = (&f, &barrier);
            s.spawn(move || {
                barrier.wait();
                f(t, t * PER_THREAD..(t + 1) * PER_THREAD);
            });
        }
    });
}

/// Each thread adds, removes and moves its own bodies. A walk through the whole tree must always find these.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn changes_and_queries() {
    let world = World::new();
    let is_inside: Vec<_> = (0..BODIES).map(|_| AtomicBool::new(false)).collect();
    let get = |i: u32| is_inside[i as usize].load(Relaxed);
    for round in 0..40 {
        parallel(|t, own| {
            let random = &mut Random::new(round * THREADS + t);
            for _ in 0..100 {
                let i = own.start + random.bits() % PER_THREAD;
                let set =
                    |ids: &[BodyID], v| ids.iter().for_each(|id| is_inside[id.get_index() as usize].store(v, Relaxed));
                if !get(i) {
                    let n = if random.bits().is_multiple_of(2) { 1 } else { 1 + random.bits() as usize % 12 };
                    let mut ids: Vec<_> = (i..own.end).filter(|&i| !get(i)).take(n).map(id).collect();
                    ids.iter().for_each(|id| world.arrays.set_bounds(id.get_index(), &random_box(random)));
                    world.add(&mut ids);
                    set(&ids, true);
                } else if random.bits().is_multiple_of(2) {
                    world.tree.remove_bodies(&world.tracking, &[id(i)]);
                    set(&[id(i)], false);
                } else {
                    world.change(id(i), &random_box(random));
                }
                let mut found = [0; PER_THREAD as usize];
                for id in world.query(&ALL).into_iter().filter(|id| own.contains(&id.get_index())) {
                    found[(id.get_index() - own.start) as usize] += 1;
                }
                own.clone().zip(found).for_each(|(i, n)| assert_eq!(n, u32::from(get(i)), "body {i}"));
            }
        });
        // Now each body must be found at its place
        let check = || {
            for i in (0..BODIES).filter(|&i| get(i)) {
                assert!(world.query(&world.arrays.get_bounds(i)).contains(&id(i)), "body {i}");
            }
        };
        check();
        world.tree.discard_old_tree();
        world.update(round % 2 == 0);
        check();
    }
}

/// All threads make boxes larger in the same few nodes: no change is lost.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn many_threads_move_all_bodies() {
    let world = World::new();
    let random = &mut Random::default();
    (0..BODIES).for_each(|i| world.arrays.set_bounds(i, &random_box(random)));
    world.add(&mut (0..BODIES).map(id).collect::<Vec<_>>());
    for round in 0..200 {
        world.tree.discard_old_tree();
        world.update(round % 2 == 0);
        parallel(|t, _| {
            // Bodies that are neighbors in the tree belong to different threads
            let random = &mut Random::new(round * THREADS + t);
            for i in (t..BODIES).step_by(THREADS as usize) {
                let mut bounds = world.arrays.get_bounds(i);
                bounds.translate(Vec3::new(random.range(-9.0, 9.0), random.range(-9.0, 9.0), random.range(-9.0, 9.0)));
                world.change(id(i), &bounds);
            }
        });
        for i in 0..BODIES {
            assert!(world.query(&world.arrays.get_bounds(i)).contains(&id(i)), "body {i}");
        }
    }
}

/// Ends the other threads, also when this one panics.
struct Stop<'a>(&'a AtomicBool);

impl Drop for Stop<'_> {
    fn drop(&mut self) {
        self.0.store(true, Relaxed);
    }
}

/// Queries during updates find all bodies once. The nodes of an old tree are free only after all queries on it, as with
/// the two locks of the broad phase.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn queries_during_updates() {
    let world = World::new();
    let random = &mut Random::default();
    (0..BODIES).for_each(|i| world.arrays.set_bounds(i, &random_box(random)));
    world.add(&mut (0..BODIES).map(id).collect::<Vec<_>>());
    let (done, num_queries) = (AtomicBool::new(false), AtomicU32::new(0));
    let locks = [(); 2].map(|()| RwLock::new(()));
    let current = AtomicUsize::new(0);
    thread::scope(|s| {
        for _ in 1..THREADS {
            s.spawn(|| {
                while !done.load(Relaxed) {
                    let _lock = loop {
                        let i = current.load(Acquire);
                        let lock = locks[i].read().unwrap();
                        // C++ does not look again. When an update and the next `frame_sync` happen between the load and the
                        // lock, it has the lock of the old tree, and the update after that can free the tree it reads.
                        if current.load(Acquire) == i {
                            break lock;
                        }
                    };
                    assert_eq!(world.query(&ALL).len(), BODIES as usize);
                    num_queries.fetch_add(1, Relaxed);
                }
            });
        }
        let _stop = Stop(&done);
        for round in 0..300 {
            drop(locks[current.load(Relaxed) ^ 1].write().unwrap());
            world.tree.discard_old_tree();
            for _ in 0..20 {
                world.change(id(random.bits() % BODIES), &random_box(random));
            }
            world.update(round % 4 == 0);
            current.store(current.load(Relaxed) ^ 1, Release);
        }
    });
    assert!(num_queries.into_inner() > 100);
}
