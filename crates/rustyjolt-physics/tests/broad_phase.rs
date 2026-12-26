// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Both broad phases against each other, with too few nodes, and with queries of other threads during updates.
#![cfg(not(loom))]
#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use rustyjolt_geometry::{AABox, OrientedBox};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering::Relaxed};
use std::thread;
use std::time::Duration;

const ALL: AABox = AABox::new(Vec3::replicate(-1.0e6), Vec3::replicate(1.0e6));

type Hits = AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape>;
type RayHits = AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay>;
type CastHits = AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastShape>;

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        4
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(layer.0 as u8 & 3)
    }
}

fn random_position(random: &mut Random) -> RVec3 {
    Vec3::new(random.range(0.0, 60.0), random.range(0.0, 60.0), random.range(0.0, 60.0)).into()
}

/// A manager with bodies that are not in the broad phase.
fn manager(max_bodies: u32, random: &mut Random) -> (BodyManager, Vec<BodyID>) {
    let bodies = BodyManager::new(max_bodies, 0, Arc::new(Layers));
    let add = |i| {
        let shape = SphereShape::new(random.range(0.1, 3.0), None).unwrap();
        let (position, layer) = (random_position(random), ObjectLayer((i % 8) as _));
        let settings = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, layer);
        bodies.add_body(Body::new(&settings, &Layers).unwrap()).ok().unwrap()
    };
    let ids = (0..max_bodies).map(add).collect();
    (bodies, ids)
}

fn add(broad_phase: &dyn BroadPhase, ids: &[BodyID]) -> Result<(), OutOfNodes> {
    let mut ids = ids.to_vec();
    let state = broad_phase.add_bodies_prepare(&mut ids)?;
    broad_phase.add_bodies_finalize(&mut ids, state)
}

fn move_body(bodies: &BodyManager, broad_phase: &dyn BroadPhase, id: BodyID, position: RVec3) {
    let mut lock = bodies.body_lock_interface().write(id).unwrap();
    lock.body().set_position_and_rotation_internal(position, Quat::identity(), true);
    broad_phase.notify_bodies_aabb_changed(&mut [id], true);
}

fn all(broad_phase: &dyn BroadPhase) -> Vec<BodyID> {
    let mut hits = Hits::default();
    broad_phase.collide_aabox(&ALL, &mut hits, &(), &());
    sorted(hits.hits)
}

fn sorted(mut ids: Vec<BodyID>) -> Vec<BodyID> {
    rustyjolt_core::quick_sort(&mut ids, |a, b| a.get_index() < b.get_index());
    ids
}

/// The bodies that each query finds.
fn queries(broad_phase: &dyn BroadPhase, random: &mut Random) -> Vec<Vec<BodyID>> {
    let center = Vec3::from(random_position(random));
    let direction = Vec3::from(random_position(random)) - center;
    let half = Vec3::new(random.range(0.1, 20.0), random.range(0.1, 20.0), random.range(0.1, 20.0));
    let box_ = AABox::new(center - half, center + half);
    let orientation = Mat44::rotation_translation(Quat::rotation(Vec3::axis_y(), random.range(0.0, 3.0)), center);
    let mut hits = [(); 4].map(|()| Hits::default());
    let (mut ray, mut cast) = (RayHits::default(), CastHits::default());
    broad_phase.collide_aabox(&box_, &mut hits[0], &(), &());
    broad_phase.collide_sphere(center, half[0], &mut hits[1], &(), &());
    broad_phase.collide_point(center, &mut hits[2], &(), &());
    broad_phase.collide_oriented_box(&OrientedBox { orientation, half_extents: half }, &mut hits[3], &(), &());
    broad_phase.cast_ray(&RayCast { origin: center, direction }, &mut ray, &(), &());
    broad_phase.cast_aabox(&AABoxCast { box_, direction }, &mut cast, &(), &());
    let casts = [ray.hits, cast.hits].map(|hits| hits.iter().map(|hit| hit.body_id).collect());
    hits.into_iter().map(|hits| hits.hits).chain(casts).map(sorted).collect()
}

#[test]
fn brute_force_finds_the_same_as_the_tree() {
    let random = &mut Random::new(1);
    let (bodies, ids) = manager(300, random);
    let (tree, brute_force) = (BroadPhaseQuadTree::new(&bodies), BroadPhaseBruteForce::new(&bodies));
    let mut num_hits = [0; 6];
    // Both have the same bodies, so both set the same flags
    add(&tree, &ids).unwrap();
    for id in &ids {
        bodies.arrays().set_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE, false);
    }
    add(&brute_force, &ids).unwrap();
    for _ in 0..30 {
        for _ in 0..50 {
            let id = ids[random.bits() as usize % ids.len()];
            move_body(&bodies, &tree, id, random_position(random));
        }
        let seed = random.bits();
        // Before the update a moved body is also at its old place
        let [found, expected] = [&tree as &dyn BroadPhase, &brute_force].map(|b| queries(b, &mut Random::new(seed)));
        for (found, expected) in found.iter().zip(&expected) {
            assert!(expected.iter().all(|id| found.contains(id)));
        }
        tree.optimize().unwrap();
        for _ in 0..20 {
            let seed = random.bits();
            let [found, expected] =
                [&tree as &dyn BroadPhase, &brute_force].map(|b| queries(b, &mut Random::new(seed)));
            assert_eq!(found, expected);
            num_hits.iter_mut().zip(found).for_each(|(n, found)| *n += found.len());
        }
        assert_eq!(tree.get_bounds(), brute_force.get_bounds());
    }
    assert!(num_hits.iter().all(|&n| n > 20), "{num_hits:?}");
}

/// Not in C++. The hits are not sorted here: their order shows the shape of the trees.
#[test]
fn optimize_changed_does_not_depend_on_the_past() {
    let random = &mut Random::new(2);
    let (bodies, ids) = manager(300, random);
    let old = BroadPhaseQuadTree::new(&bodies);
    add(&old, &ids).unwrap();
    old.optimize_changed().unwrap();
    let hits = |broad_phase: &dyn BroadPhase| {
        let mut hits = Hits::default();
        broad_phase.collide_aabox(&ALL, &mut hits, &(), &());
        hits.hits
    };
    let clear = |ids: &[BodyID]| {
        for id in ids {
            bodies.arrays().set_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE, false);
        }
    };
    for round in 0..30 {
        // Some rounds change one layer only, and some end with an update of the step
        for _ in 0..50 {
            let id = ids[random.bits() as usize % ids.len()];
            if round % 3 != 0 || id.get_index() % 8 == 0 {
                move_body(&bodies, &old, id, random_position(random));
            }
        }
        if round % 2 == 0 {
            let _lock = old.lock_modifications();
            old.update_finalize(old.update_prepare().unwrap());
        }
        old.optimize_changed().unwrap();
        clear(&ids);
        let new = BroadPhaseQuadTree::new(&bodies);
        ids.iter().rev().for_each(|&id| add(&new, &[id]).unwrap());
        assert_ne!(hits(&old), hits(&new), "the order of the changes shows before");
        new.optimize_changed().unwrap();
        assert_eq!(hits(&old), hits(&new));
        assert_eq!(old.get_bounds(), new.get_bounds());
    }
    // A body that gets smaller makes no box of the tree larger, but the tree is not the one of the new bodies
    let shape = SphereShape::new(0.01, None).unwrap();
    let mut lock = bodies.body_lock_interface().write(ids[0]).unwrap();
    lock.body().set_shape_internal(shape.into(), false).unwrap();
    drop(lock);
    old.notify_bodies_aabb_changed(&mut [ids[0]], true);
    old.optimize_changed().unwrap();
    let new = BroadPhaseQuadTree::new(&bodies);
    clear(&ids);
    add(&new, &ids).unwrap();
    new.optimize_changed().unwrap();
    assert_eq!((hits(&old), old.get_bounds()), (hits(&new), new.get_bounds()));
}

/// Nodes of removed bodies are free only after an update. An add that fails adds nothing, in no layer.
#[test]
fn out_of_nodes() {
    let random = &mut Random::new(2);
    let (mut num_finalize, mut num_partial) = (0, 0);
    for _ in 0..40 {
        let (bodies, ids) = manager(100, random);
        let tree = BroadPhaseQuadTree::new(&bodies);
        // Until there are no nodes
        while add(&tree, &ids).is_ok() {
            tree.remove_bodies(&mut ids.clone());
        }
        let one_layer: Vec<_> = ids.iter().copied().step_by(4).take(5).collect();
        while add(&tree, &one_layer).is_ok() {
            tree.remove_bodies(&mut one_layer.clone());
        }
        assert!(all(&tree).is_empty());
        let mut inside = Vec::new();
        let mut outside = ids.clone();
        // Few bodies need no node before the root of their tree is full
        loop {
            let n = 1 + random.bits() as usize % 3;
            let mut new: Vec<_> = (0..n).map(|_| outside.swap_remove(random.bits() as usize % outside.len())).collect();
            let result = tree.add_bodies_prepare(&mut new).map(|state| {
                let num_layers = state.layers.len();
                (tree.add_bodies_finalize(&mut new, state), num_layers)
            });
            match result {
                Ok((Ok(()), _)) => {
                    inside.extend(new);
                    continue;
                }
                Ok((Err(OutOfNodes), num_layers)) => {
                    num_finalize += 1;
                    num_partial += usize::from(num_layers > 1);
                }
                Err(OutOfNodes) => {}
            }
            for id in &new {
                assert!(!bodies.arrays().get_flag(id.get_index(), body_flags::IS_IN_BROAD_PHASE));
            }
            break;
        }
        let inside = sorted(inside);
        assert_eq!(all(&tree), inside);
        // An update has its own nodes
        tree.optimize().unwrap();
        assert_eq!(all(&tree), inside);
        tree.remove_bodies(&mut inside.clone());
        assert!(all(&tree).is_empty());
        tree.optimize().unwrap();
        add(&tree, &ids).unwrap();
        assert_eq!(all(&tree), ids);
    }
    assert!(num_finalize > 5 && num_partial > 2, "{num_finalize} {num_partial}");
}

/// Finds all bodies, and searches again in the first hit.
struct Nested<'a> {
    broad_phase: &'a dyn BroadPhase,
    num_hits: usize,
}

impl CollisionCollector<BodyID, CollisionCollectorTraitsCollideShape> for Nested<'_> {
    fn get_early_out_fraction(&self) -> f32 {
        f32::MAX
    }

    fn reset_early_out_fraction(&mut self, _: f32) {}

    fn set_context(&mut self, _: Option<&TransformedShape>) {}

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    fn add_hit(&mut self, _: &BodyID) {
        if self.num_hits == 0 {
            // `frame_sync` can wait now for the first query
            thread::yield_now();
            assert_eq!(all(self.broad_phase).len(), 200);
        }
        self.num_hits += 1;
    }
}

/// Calls a function in each hit.
struct Call<F>(F);

impl<F: FnMut()> CollisionCollector<BodyID, CollisionCollectorTraitsCollideShape> for Call<F> {
    fn get_early_out_fraction(&self) -> f32 {
        f32::MAX
    }

    fn reset_early_out_fraction(&mut self, _: f32) {}

    fn set_context(&mut self, _: Option<&TransformedShape>) {}

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    fn add_hit(&mut self, _: &BodyID) {
        self.0();
    }
}

/// `optimize` frees the nodes of the old tree, so it waits for a query in another thread. In the collector it panics.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn optimize_waits_for_a_query() {
    let (bodies, ids) = manager(1, &mut Random::new(4));
    let tree = BroadPhaseQuadTree::new(&bodies);
    add(&tree, &ids).unwrap();
    let is_done = AtomicBool::new(false);
    thread::scope(|threads| {
        let mut call = Call(|| {
            threads.spawn(|| {
                tree.optimize().unwrap();
                is_done.store(true, Relaxed);
            });
            thread::sleep(Duration::from_millis(100));
            assert!(!is_done.load(Relaxed));
            for wait in [&|| _ = tree.optimize(), &|| tree.frame_sync()] as [&dyn Fn(); 2] {
                let error = catch_unwind(AssertUnwindSafe(wait)).unwrap_err();
                assert!(error.downcast_ref::<String>().unwrap().contains("this thread runs a collector"));
            }
        });
        tree.collide_aabox(&ALL, &mut call, &(), &());
    });
    assert!(is_done.into_inner());
    tree.optimize().unwrap();
}

/// Also for a query in `with_constraint`: its thread has the mark of a step, but it is not a job, which needs no lock.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn optimize_waits_for_a_query_in_with_constraint() {
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 1,
        num_body_mutexes: 0,
        max_body_pairs: 1,
        max_contact_constraints: 1,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(()),
        object_layer_pair_filter: Arc::new(()),
    })
    .unwrap();
    let interface = system.get_body_interface();
    let shape = SphereShape::new(1.0, None).unwrap();
    let settings =
        BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), EMotionType::Dynamic, ObjectLayer(0));
    let id = interface.create_and_add_body(&settings, EActivation::DontActivate).unwrap();
    let constraint = interface.create_constraint(&DistanceConstraintSettings::default(), id, BodyID::INVALID).unwrap();
    let constraint = system.add_constraint(constraint);
    let (is_done, mut num_hits) = (AtomicBool::new(false), 0);
    thread::scope(|threads| {
        let mut call = Call(|| {
            threads.spawn(|| {
                system.optimize_broad_phase().unwrap();
                is_done.store(true, Relaxed);
            });
            thread::sleep(Duration::from_millis(100));
            assert!(!is_done.load(Relaxed));
            num_hits += 1;
        });
        let query = system.get_broad_phase_query();
        system.with_constraint(constraint, |_| query.collide_aabox(&ALL, &mut call, &(), &())).unwrap();
    });
    assert!(is_done.into_inner());
    assert_eq!(num_hits, 1);
}

/// An update with a new tree in each of its collision steps. The next one waits for a query that began before it.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn update_with_several_steps_waits_for_a_query() {
    for num_steps in 1..=4 {
        let (bodies, ids) = manager(8, &mut Random::new(5));
        let tree = BroadPhaseQuadTree::new(&bodies);
        add(&tree, &ids).unwrap();
        let is_done = AtomicBool::new(false);
        thread::scope(|threads| {
            let mut is_first = true;
            let mut call = Call(|| {
                if std::mem::take(&mut is_first) {
                    threads.spawn(|| {
                        tree.frame_sync();
                        for _ in 0..num_steps {
                            let _lock = tree.lock_modifications();
                            tree.update_finalize(tree.update_prepare().unwrap());
                        }
                        tree.frame_sync();
                        is_done.store(true, Relaxed);
                    });
                    thread::sleep(Duration::from_millis(50));
                    assert!(!is_done.load(Relaxed), "{num_steps} steps");
                }
            });
            tree.collide_aabox(&ALL, &mut call, &(), &());
        });
        assert_eq!(all(&tree), ids);
    }
}

/// Ends the other threads, also when this one panics.
struct Stop<'a>(&'a AtomicBool);

impl Drop for Stop<'_> {
    fn drop(&mut self) {
        self.0.store(true, Relaxed);
    }
}

/// Queries during updates, changes and `optimize` find each body once.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn queries_during_updates() {
    let random = &mut Random::new(3);
    let (bodies, ids) = manager(200, random);
    let tree = BroadPhaseQuadTree::new(&bodies);
    add(&tree, &ids).unwrap();
    let (done, num_queries) = (AtomicBool::new(false), AtomicU32::new(0));
    thread::scope(|s| {
        for _ in 0..3 {
            s.spawn(|| {
                // When all queries panic, the wait below must not go on
                let _stop = Stop(&done);
                while !done.load(Relaxed) {
                    let mut hits = Nested { broad_phase: &tree, num_hits: 0 };
                    tree.collide_aabox(&ALL, &mut hits, &(), &());
                    assert_eq!(hits.num_hits, 200);
                    num_queries.fetch_add(1, Relaxed);
                }
            });
        }
        let _stop = Stop(&done);
        for round in 0..500 {
            for _ in 0..10 {
                move_body(&bodies, &tree, ids[random.bits() as usize % ids.len()], random_position(random));
            }
            if round % 5 == 0 {
                tree.optimize().unwrap();
            } else {
                tree.frame_sync();
                let _lock = tree.lock_modifications();
                let state = tree.update_prepare().unwrap();
                thread::yield_now();
                tree.update_finalize(state);
            }
        }
        while num_queries.load(Relaxed) < 100 && !done.load(Relaxed) {
            thread::yield_now();
        }
    });
}
