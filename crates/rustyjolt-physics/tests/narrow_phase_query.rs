// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What collectors and filters can do in a query, queries in the callbacks of a step, and queries next to updates.

#[path = "common/scene.rs"]
#[allow(dead_code)] // Only the world
mod scene;

use rustyjolt_core::quick_sort;
use rustyjolt_core::sync::{AtomicBool, AtomicU32, Ordering::Relaxed};
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, Mutex};
use std::thread;

const LIMITS: [u32; 3] = [200, 1000, 1000];
const RAY: RRayCast = RRayCast { origin: RVec3::zero(), direction: Vec3::new(20.0, 0.0, 0.0) };

fn cube(half_extent: f32) -> Shape {
    BoxShape::new(Vec3::replicate(half_extent), 0.0, None).unwrap().into()
}

fn add(system: &PhysicsSystem, position: RVec3, motion_type: EMotionType) -> BodyID {
    let layer = ObjectLayer((motion_type != EMotionType::Static).into());
    let settings = BodyCreationSettings::new(cube(0.5), position, Quat::identity(), motion_type, layer);
    system.get_body_interface().create_and_add_body(&settings, EActivation::DontActivate).unwrap()
}

/// 5 cubes in a row at X = 2, 4, .. 10.
fn row() -> (PhysicsSystem, Vec<BodyID>) {
    let system = scene::system(LIMITS);
    let ids = (1..=5).map(|i| add(&system, RVec3::new((2 * i) as Real, 0.0, 0.0), EMotionType::Dynamic)).collect();
    (system, ids)
}

/// Calls functions with the ID of the body.
struct Call<B, H> {
    on_body: B,
    on_hit: H,
    context: Option<TransformedShape>,
}

fn on_body<B: FnMut(BodyID)>(on_body: B) -> Call<B, fn(BodyID)> {
    Call { on_body, on_hit: |_| {}, context: None }
}

fn on_hit<H: FnMut(BodyID)>(on_hit: H) -> Call<fn(BodyID), H> {
    Call { on_body: |_| {}, on_hit, context: None }
}

impl<R, T: CollisionCollectorTraits, B: FnMut(BodyID), H: FnMut(BodyID)> CollisionCollector<R, T> for Call<B, H> {
    fn get_early_out_fraction(&self) -> f32 {
        T::INITIAL_EARLY_OUT_FRACTION
    }

    fn reset_early_out_fraction(&mut self, _: f32) {}

    fn set_context(&mut self, context: Option<&TransformedShape>) {
        self.context = context.cloned();
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.context.as_ref()
    }

    fn on_body(&mut self, body: BodyRef) {
        (self.on_body)(body.get_id());
    }

    fn add_hit(&mut self, _: &R) {
        (self.on_hit)(TransformedShape::get_body_id(self.context.as_ref()));
    }
}

/// Calls functions before and after the lock.
struct CallFilter<A, B>(A, B);

impl<A: Fn(BodyID), B: Fn(BodyID)> BodyFilter for CallFilter<A, B> {
    fn should_collide(&self, id: BodyID) -> bool {
        self.0(id);
        true
    }

    fn should_collide_locked(&self, body: BodyRef) -> bool {
        self.1(body.get_id());
        true
    }
}

const NUM_QUERIES: usize = 7;

/// Query number `i`. Each of them finds the row.
fn query<C>(query: NarrowPhaseQuery, i: usize, c: &mut C, filter: &dyn BodyFilter)
where
    C: CollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay>
        + CollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>
        + CollisionCollector<CollidePointResult, CollisionCollectorTraitsCollidePoint>
        + CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>
        + CollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape>,
{
    let (shape, all, one, zero) = (cube(10.0), ShapeFilterArg::default(), Vec3::one(), RVec3::zero());
    let settings = CollideShapeSettings::default();
    let transform = RMat44::translation(zero);
    match i {
        0 => query.cast_ray_all(&RAY, &RayCastSettings::default(), c, &(), &(), filter, all),
        1 => query.collide_shape(&shape, one, transform, &settings, zero, c, &(), &(), filter, all),
        2 => query.collide_shape_with_internal_edge_removal(
            &shape,
            one,
            transform,
            &settings,
            zero,
            c,
            &(),
            &(),
            filter,
            all,
        ),
        3 => {
            let (shape, settings) = (cube(0.1), ShapeCastSettings::default());
            query.cast_shape(
                &RShapeCast::new(&shape, one, transform, RAY.direction),
                &settings,
                zero,
                c,
                &(),
                &(),
                filter,
                all,
            );
        }
        4 => {
            let bounds = AABox::from_center_and_radius(Vec3::zero(), 20.0);
            query.collect_transformed_shapes(&bounds, c, &(), &(), filter, all);
        }
        5 => (1..=5).for_each(|i| {
            query.collide_point(RVec3::new((2 * i) as Real, 0.0, 0.0), c, &(), &(), filter, all);
        }),
        // The only one without a collector
        _ => _ = query.cast_ray(&RAY, 1.0 + f32::EPSILON, &(), &(), filter),
    }
}

fn message(f: impl FnOnce()) -> String {
    let error = catch_unwind(AssertUnwindSafe(f)).expect_err("no panic");
    error.downcast_ref::<String>().unwrap().clone()
}

#[test]
fn a_collector_can_remove_the_body_that_it_hits() {
    for i in 0..NUM_QUERIES - 1 {
        let (system, ids) = row();
        let mut found = Vec::new();
        let mut collector = on_hit(|id| {
            let bodies = system.get_body_interface();
            // The query has a copy of the shape, and the hit is after the test of the shape or in it
            bodies.set_shape(id, cube(3.0), true, EActivation::Activate).unwrap();
            bodies.deactivate_body(id);
            bodies.remove_body(id);
            bodies.destroy_body(id);
            found.push(id);
        });
        query(system.get_narrow_phase_query(), i, &mut collector, &());
        quick_sort(&mut found, |a, b| a.get_index() < b.get_index());
        assert_eq!(found, ids, "query {i}");
        assert_eq!(system.get_num_bodies(), 0);
    }
}

/// The filter gets the body before the lock, so there the body can go away.
#[test]
fn a_body_that_is_gone_is_skipped() {
    for i in 0..NUM_QUERIES {
        for destroy in [false, true] {
            let (system, ids) = row();
            let bodies = system.get_body_interface();
            let filter = CallFilter(
                |id| {
                    if bodies.is_added(id) {
                        bodies.remove_body(id);
                        if destroy {
                            bodies.destroy_body(id);
                        }
                    }
                },
                |id| panic!("{id:?} is locked"),
            );
            let mut collector = Call { on_body: |_| panic!("a body"), on_hit: |_| panic!("a hit"), context: None };
            query(system.get_narrow_phase_query(), i, &mut collector, &filter);
            assert_eq!(system.get_num_bodies() as usize, if destroy { 0 } else { ids.len() });
        }
    }
}

#[test]
fn a_collector_can_start_a_query() {
    let (system, ids) = row();
    for i in 0..NUM_QUERIES - 1 {
        let mut num_hits = 0;
        let mut collector = on_hit(|_| {
            for j in 0..NUM_QUERIES - 1 {
                query(system.get_narrow_phase_query(), j, &mut on_hit(|_| num_hits += 1), &());
            }
        });
        query(system.get_narrow_phase_query(), i, &mut collector, &());
        assert_eq!(num_hits, ids.len() * ids.len() * (NUM_QUERIES - 1), "query {i}");
    }
}

/// All of this would wait forever.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn wrong_calls_panic() {
    let (system, ids) = row();
    let jobs = scene::jobs(1);
    let bodies = system.get_body_interface();
    let narrow_phase = system.get_narrow_phase_query();
    let lock = |_: BodyID| _ = bodies.get_position(ids[0]);
    for i in 0..NUM_QUERIES {
        let filter = CallFilter(|_| {}, lock);
        assert!(message(|| query(narrow_phase, i, &mut on_hit(|_| {}), &filter)).contains("PerBody"));
        for j in 0..NUM_QUERIES {
            let filter = CallFilter(|_| {}, |_| query(narrow_phase, j, &mut on_hit(|_| {}), &()));
            assert!(message(|| query(narrow_phase, i, &mut on_hit(|_| {}), &filter)).contains("PerBody"));
        }

        let _lock = system.get_body_lock_interface().read(ids[0]).unwrap();
        assert!(message(|| query(narrow_phase, i, &mut on_hit(|_| {}), &())).contains("PerBody"));
        drop(_lock);

        if i == NUM_QUERIES - 1 {
            break; // It has no collector
        }
        assert!(message(|| query(narrow_phase, i, &mut on_body(lock), &())).contains("PerBody"));
        let waits: [&dyn Fn(); 4] = [
            &|| _ = system.update(0.01, 1, &jobs),
            &|| _ = system.optimize_broad_phase(),
            &|| _ = system.save_state(&mut StateRecorder::default(), EStateRecorderState::ALL, None),
            &|| _ = system.restore_state(&mut StateRecorder::default(), None),
        ];
        for wait in waits {
            let message = message(|| query(narrow_phase, i, &mut on_hit(|_| wait()), &()));
            assert!(message.contains("this thread runs a collector"), "{message}");
        }
    }
    // Nothing is locked any more
    assert_eq!(system.update(0.01, 1, &jobs), EPhysicsUpdateError::NONE);
    let hit = narrow_phase.cast_ray(&RAY, 1.0 + f32::EPSILON, &(), &(), &()).unwrap();
    assert_eq!(hit.body_id, ids[0]);
}

/// A query without bodies panics too, so that a wrong call does not depend on the world.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn a_wrong_query_panics_without_bodies() {
    let system = scene::system(LIMITS);
    let settings =
        BodyCreationSettings::new(cube(0.5), RVec3::zero(), Quat::identity(), EMotionType::Static, ObjectLayer(0));
    let id = system.get_body_interface().create_body(&settings).unwrap();
    let _lock = system.get_body_lock_interface().read(id).unwrap();
    for i in 0..NUM_QUERIES {
        assert!(message(|| query(system.get_narrow_phase_query(), i, &mut on_hit(|_| {}), &())).contains("PerBody"));
    }
}

#[test]
fn the_fraction_of_a_ray() {
    let (system, ids) = row();
    let cast = |length: f32, max_fraction| {
        let ray = RRayCast { origin: RVec3::zero(), direction: Vec3::new(length, 0.0, 0.0) };
        let hit = system.get_narrow_phase_query().cast_ray(&ray, max_fraction, &(), &(), &());
        hit.map(|hit| (hit.body_id, hit.fraction))
    };
    const MAX: f32 = 1.0 + f32::EPSILON;
    assert_eq!(cast(3.0, MAX), Some((ids[0], 0.5)));
    assert_eq!(cast(1.5, MAX), Some((ids[0], 1.0)));
    // The hit must be closer than the maximum. C++ returns true for the first of these.
    assert_eq!(cast(3.0, 0.5), None);
    assert_eq!(cast(1.5, 1.0), None);
    assert_eq!(cast(1.4, MAX), None);
    // The body is behind the end of the ray
    assert_eq!(cast(1.0, 10.0), None);
    assert_eq!(cast(3.0, f32::NAN), None);
    assert_eq!(cast(f32::NAN, MAX), None);
}

/// Makes all queries in all callbacks, and counts the callbacks.
struct Queries {
    system: Mutex<Option<Arc<PhysicsSystem>>>,
    counts: [AtomicU32; 6],
}

impl Queries {
    fn call(&self, place: usize, step: StepContext) {
        for i in 0..NUM_QUERIES - 1 {
            let mut bodies = Vec::new();
            query(step.narrow_phase_query(), i, &mut on_hit(|id| bodies.push(id)), &());
            assert!(bodies.iter().any(|id| id.get_index() == 0), "query {i} in callback {place}");
        }
        assert!(step.narrow_phase_query().cast_ray(&RAY, 2.0, &(), &(), &()).is_some());
        // That of the system locks
        if let Some(system) = &*self.system.lock().unwrap() {
            let message = message(|| {
                system.get_narrow_phase_query().cast_ray(&RAY, 2.0, &(), &(), &());
            });
            assert!(message.contains("`NarrowPhaseQuery::cast_ray` locks") && message.contains("context"), "{message}");
        }
        self.counts[place].fetch_add(1, Relaxed);
    }
}

impl PhysicsStepListener for Queries {
    fn on_step(&self, context: &StepListenerContext) {
        self.call(0, context.step);
    }
}

impl ContactListener for Queries {
    fn on_contact_validate(
        &self,
        step: StepContext,
        _: BodyRef,
        _: BodyRef,
        _: RVec3,
        _: &CollideShapeResult,
    ) -> ValidateResult {
        self.call(1, step);
        ValidateResult::AcceptContact
    }

    fn on_contact_added(
        &self,
        step: StepContext,
        _: BodyRef,
        _: BodyRef,
        _: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        settings.report_contact_solved = true;
        self.call(2, step);
    }

    fn on_contact_persisted(
        &self,
        step: StepContext,
        _: BodyRef,
        _: BodyRef,
        _: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        settings.report_contact_solved = true;
        self.call(3, step);
    }

    fn on_contact_solved(&self, step: StepContext, _: BodyRef, _: BodyRef, _: &SolvedContactManifold) {
        self.call(4, step);
    }

    fn on_contact_removed(&self, step: StepContext, _: &SubShapeIDPair) {
        self.call(5, step);
    }
}

#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn a_query_in_each_callback_of_a_step() {
    for num_threads in [1, 4] {
        let system = Arc::new(scene::system(LIMITS));
        // The queries find the first 5
        (1..=5).for_each(|i| _ = add(&system, RVec3::new((2 * i) as Real, 0.0, 0.0), EMotionType::Static));
        let falling: Vec<_> = (0..20)
            .map(|i| {
                let position = RVec3::new((2 + i % 10) as Real, (1 + i / 10) as Real, 0.0);
                let id = add(&system, position, EMotionType::Dynamic);
                system.get_body_interface().activate_bodies(&[id]);
                id
            })
            .collect();
        let queries = Arc::new(Queries { system: Mutex::new(Some(system.clone())), counts: Default::default() });
        system.set_contact_listener(Some(queries.clone()));
        system.add_step_listener(queries.clone());
        let jobs = scene::jobs(num_threads);
        for step in 0..10 {
            if step == 5 {
                let bodies = system.get_body_interface();
                falling[10..].iter().for_each(|&id| {
                    bodies.set_position(id, RVec3::new(0.0, 100.0, 0.0), EActivation::Activate);
                    bodies.set_linear_velocity(id, Vec3::zero());
                });
            }
            assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
        }
        assert!(queries.counts.iter().all(|count| count.load(Relaxed) > 0), "{:?}", queries.counts);
        *queries.system.lock().unwrap() = None; // It has a reference to itself
    }
}

/// The user can give another broad phase. This one has a lock for its list of bodies.
#[test]
fn the_brute_force_broad_phase_does_not_hang() {
    for i in 0..NUM_QUERIES {
        let manager = BodyManager::new(5, 0, Arc::new(scene::Layers));
        let broad_phase = BroadPhaseBruteForce::new(&manager);
        let mut ids: Vec<_> = (1..=5)
            .map(|x| {
                let position = RVec3::new((2 * x) as Real, 0.0, 0.0);
                let settings = BodyCreationSettings::new(
                    cube(0.5),
                    position,
                    Quat::identity(),
                    EMotionType::Static,
                    ObjectLayer(0),
                );
                manager.add_body(Body::new(&settings, &scene::Layers).unwrap()).ok().unwrap()
            })
            .collect();
        let state = broad_phase.add_bodies_prepare(&mut ids).unwrap();
        broad_phase.add_bodies_finalize(&mut ids, state).unwrap();
        // The first call removes the other bodies, so no query sees them
        let calls = Mutex::new(Vec::new());
        let filter = CallFilter(
            |id| {
                let mut calls = calls.lock().unwrap();
                if calls.is_empty() {
                    broad_phase
                        .remove_bodies(&mut ids.iter().copied().filter(|&other| other != id).collect::<Vec<_>>());
                }
                calls.push(id);
            },
            |_| {},
        );
        query(NarrowPhaseQuery::new(&manager, &broad_phase), i, &mut on_hit(|_| {}), &filter);
        assert_eq!(calls.into_inner().unwrap(), [ids[0]], "query {i}");
    }
}

/// Queries of 3 threads next to updates, while bodies come and go. The static row is always found.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn queries_during_updates() {
    let (system, _) = row();
    let fixed: Vec<_> =
        (1..=5).map(|i| add(&system, RVec3::new((2 * i) as Real, 0.0, 0.0), EMotionType::Static)).collect();
    let (done, num_queries) = (AtomicBool::new(false), AtomicU32::new(0));
    thread::scope(|threads| {
        for _ in 0..3 {
            threads.spawn(|| {
                for i in (0..NUM_QUERIES - 1).cycle() {
                    if done.load(Relaxed) {
                        break;
                    }
                    let mut found = Vec::new();
                    let mut collector = on_hit(|id| found.push(id));
                    query(system.get_narrow_phase_query(), i, &mut collector, &());
                    let is_found = fixed.iter().all(|id| found.contains(id));
                    if !is_found {
                        done.store(true, Relaxed);
                    }
                    assert!(is_found, "query {i}");
                    num_queries.fetch_add(1, Relaxed);
                }
            });
        }
        let jobs = scene::jobs(2);
        let bodies = system.get_body_interface();
        let mut round = 0;
        while !done.load(Relaxed) && (round < 200 || num_queries.load(Relaxed) < 500) {
            let ids: Vec<_> = (0..10)
                .map(|i| {
                    let id = add(&system, RVec3::new(i as Real, 1.0, 0.0), EMotionType::Dynamic);
                    bodies.activate_bodies(&[id]);
                    id
                })
                .collect();
            assert_eq!(system.update(1.0 / 60.0, 2, &jobs), EPhysicsUpdateError::NONE);
            if round % 10 == 0 {
                system.optimize_broad_phase().unwrap();
            }
            for id in ids {
                bodies.remove_body(id);
                bodies.destroy_body(id);
            }
            round += 1;
        }
        done.store(true, Relaxed);
    });
}
