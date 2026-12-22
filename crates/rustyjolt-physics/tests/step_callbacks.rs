// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the callbacks for contacts can do, full caches, and that the number of threads changes nothing.

#[path = "common/scene.rs"]
#[allow(dead_code)] // Only the world
mod scene;

use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_core::{Barrier, quick_sort};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, Mutex, Weak};
use std::time::{Duration, Instant};

/// A floor and layers of spheres and boxes that touch.
fn pile(limits: [u32; 3], size: u32) -> PhysicsSystem {
    let system = scene::system(limits);
    let bodies = system.get_body_interface();
    let floor = BoxShape::new(Vec3::new(20.0, 1.0, 20.0), DEFAULT_CONVEX_RADIUS, None).unwrap();
    let (position, rotation) = (RVec3::new(0.0, -1.0, 0.0), Quat::identity());
    let settings = BodyCreationSettings::new(floor, position, rotation, EMotionType::Static, ObjectLayer(0));
    bodies.create_and_add_body(&settings, EActivation::DontActivate).unwrap();
    let shapes: [Shape; 2] = [
        SphereShape::new(0.5, None).unwrap().into(),
        BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None).unwrap().into(),
    ];
    for i in 0..size * size * size {
        let place = [i % size, i / (size * size), i / size % size].map(|n| 0.95 * n as Real);
        let motion = if i % 11 == 5 { EMotionType::Kinematic } else { EMotionType::Dynamic };
        let position = RVec3::new(place[0], place[1] + 0.49, place[2]);
        let mut settings =
            BodyCreationSettings::new(shapes[i as usize % 2].clone(), position, rotation, motion, ObjectLayer(1));
        settings.is_sensor = i % 13 == 7;
        settings.enhanced_internal_edge_removal = i % 3 == 0;
        settings.use_manifold_reduction = i % 5 != 0;
        settings.user_data = i.into();
        let activation = if i % 4 == 1 { EActivation::DontActivate } else { EActivation::Activate };
        bodies.create_and_add_body(&settings, activation).unwrap();
    }
    system
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Callback {
    None,
    Validate,
    Added,
    Persisted,
    Removed,
    Solved,
    Filter,
}

/// Calls a function that locks in one of the callbacks.
struct Caller {
    system: Weak<PhysicsSystem>,
    place: AtomicU32,
}

impl Caller {
    fn call(&self, place: Callback) {
        if self.place.load(Relaxed) == place as u32 {
            self.system.upgrade().unwrap().get_body_interface().get_position(BodyID::new(0));
        }
    }
}

impl ContactListener for Caller {
    fn on_contact_validate(
        &self,
        _: StepContext,
        _: BodyRef,
        _: BodyRef,
        _: RVec3,
        _: &CollideShapeResult,
    ) -> ValidateResult {
        self.call(Callback::Validate);
        ValidateResult::AcceptContact
    }

    fn on_contact_added(
        &self,
        _: StepContext,
        _: BodyRef,
        _: BodyRef,
        _: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        settings.report_contact_solved = true;
        self.call(Callback::Added);
    }

    fn on_contact_persisted(
        &self,
        _: StepContext,
        _: BodyRef,
        _: BodyRef,
        _: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        settings.report_contact_solved = true;
        self.call(Callback::Persisted);
    }

    fn on_contact_removed(&self, _: StepContext, _: &SubShapeIDPair) {
        self.call(Callback::Removed);
    }

    fn on_contact_solved(&self, _: StepContext, _: BodyRef, _: BodyRef, _: &SolvedContactManifold) {
        self.call(Callback::Solved);
    }
}

impl SimShapeFilter for Caller {
    fn should_collide(&self, _: BodyRef, _: &Shape, _: SubShapeID, _: BodyRef, _: &Shape, _: SubShapeID) -> bool {
        self.call(Callback::Filter);
        true
    }
}

/// A function that locks would wait forever in a callback, so it panics. After that the system works.
#[test]
fn a_locking_call_in_a_contact_callback_panics() {
    use Callback::*;
    let system = Arc::new(pile([200, 1000, 1000], 3));
    let caller = Arc::new(Caller { system: Arc::downgrade(&system), place: AtomicU32::new(0) });
    system.set_contact_listener(Some(caller.clone()));
    system.set_sim_shape_filter(Some(caller.clone()));
    let bodies = system.get_bodies();
    for num_threads in [1, 4] {
        let jobs = scene::jobs(num_threads);
        for place in [Validate, Added, Persisted, Removed, Solved, Filter] {
            let steps = || {
                let interface = system.get_body_interface();
                interface.activate_bodies(&bodies);
                for step in 0..10 {
                    if step == 5 {
                        // Contacts go away
                        bodies[1..].iter().for_each(|&id| {
                            interface.set_position(
                                id,
                                RVec3::new(3.0 * id.get_index() as Real, 50.0, 0.0),
                                EActivation::Activate,
                            )
                        });
                    }
                    assert_eq!(system.update(0.01, 1, &jobs), EPhysicsUpdateError::NONE);
                }
                bodies[1..].iter().for_each(|&id| {
                    let i = id.get_index() - 1;
                    let place = [i % 3, i / 9, i / 3 % 3].map(|n| 0.95 * n as Real);
                    let position = RVec3::new(place[0], place[1] + 0.49, place[2]);
                    interface.set_linear_and_angular_velocity(id, Vec3::zero(), Vec3::zero());
                    interface.set_position_and_rotation(id, position, Quat::identity(), EActivation::Activate);
                });
            };
            steps();
            caller.place.store(place as u32, Relaxed);
            let panic = catch_unwind(AssertUnwindSafe(steps)).expect_err("the callback was called");
            let message = panic.downcast_ref::<String>().unwrap();
            assert!(message.contains("use the context of the callback"), "{place:?}: {message}");
            caller.place.store(None as u32, Relaxed);
            steps();
        }
    }
}

/// Too many pairs or contacts give an error. The rest of the contacts is used, and nothing panics.
#[test]
fn full_caches_give_errors() {
    for num_threads in [1, 4, 13] {
        let jobs = scene::jobs(num_threads);
        let errors = |max_body_pairs, max_contact_constraints| {
            let system = pile([200, max_body_pairs, max_contact_constraints], 5);
            (0..10).fold(0, |errors, _| errors | system.update(1.0 / 60.0, 1, &jobs).0)
        };
        assert_eq!(errors(4096, 4096), 0);
        assert_eq!(errors(4096, 100), EPhysicsUpdateError::CONTACT_CONSTRAINTS_FULL.0);
        // Pairs and manifolds share their memory, so both are full
        let full = EPhysicsUpdateError::MANIFOLD_CACHE_FULL | EPhysicsUpdateError::BODY_PAIR_CACHE_FULL;
        assert_eq!(errors(4, 4) & full.0, full.0);
    }
}

/// A call: its kind, the IDs, and the bits of the depth.
type Call = (u32, [BodyID; 2], u32);

/// Rejects some contacts, and changes some others.
#[derive(Default)]
struct Chooser(Mutex<Vec<Call>>);

impl Chooser {
    fn add(&self, kind: u32, body1: BodyRef, body2: BodyRef, depth: f32) -> u32 {
        self.0.lock().unwrap().push((kind, [body1.get_id(), body2.get_id()], depth.to_bits()));
        3 * body1.get_id().get_index() + 5 * body2.get_id().get_index()
    }
}

impl ContactListener for Chooser {
    fn on_contact_validate(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        _: RVec3,
        result: &CollideShapeResult,
    ) -> ValidateResult {
        match self.add(0, body1, body2, result.penetration_depth) % 16 {
            0 => ValidateResult::RejectContact,
            1 => ValidateResult::RejectAllContactsForThisBodyPair,
            2..8 => ValidateResult::AcceptAllContactsForThisBodyPair,
            _ => ValidateResult::AcceptContact,
        }
    }

    fn on_contact_added(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        match self.add(1, body1, body2, manifold.penetration_depth) % 16 {
            3 => settings.is_sensor = true,
            4 => settings.inv_mass_scale1 = 0.5,
            5 => settings.relative_linear_surface_velocity = Vec3::new(1.0, 0.0, 0.0),
            _ => {}
        }
    }

    fn on_contact_persisted(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.on_contact_added(context, body1, body2, manifold, settings);
    }
}

impl SimShapeFilter for Chooser {
    fn should_collide(
        &self,
        body1: BodyRef,
        _: &Shape,
        _: SubShapeID,
        body2: BodyRef,
        _: &Shape,
        _: SubShapeID,
    ) -> bool {
        !self.add(2, body1, body2, 0.0).is_multiple_of(17)
    }
}

#[test]
fn threads_and_the_size_of_the_queue_change_nothing() {
    let run = |num_threads, max_in_flight_body_pairs| {
        let system = pile([400, 4096, 4096], 6);
        let chooser = Arc::new(Chooser::default());
        system.set_contact_listener(Some(chooser.clone()));
        system.set_sim_shape_filter(Some(chooser.clone()));
        system.set_physics_settings(PhysicsSettings { max_in_flight_body_pairs, ..Default::default() });
        let jobs = scene::jobs(num_threads);
        let mut all_calls = Vec::new();
        for _ in 0..30 {
            assert_eq!(system.update(1.0 / 30.0, 2, &jobs), EPhysicsUpdateError::NONE);
            let mut calls = std::mem::take(&mut *chooser.0.lock().unwrap());
            quick_sort(&mut calls, |a, b| a < b);
            all_calls.extend(calls);
        }
        let mut state = StateRecorder::default();
        system.save_state(&mut state, EStateRecorderState::ALL, None).unwrap();
        (state, all_calls)
    };
    let (state, calls) = run(1, 16384);
    assert!((0..3).all(|kind| calls.iter().any(|call| call.0 == kind)));
    for num_threads in [1, 2, 4, 8, 13] {
        for max_in_flight_body_pairs in [0, 13, 64, 16384] {
            let (other_state, other_calls) = run(num_threads, max_in_flight_body_pairs);
            assert!(other_calls == calls, "{num_threads} threads, {max_in_flight_body_pairs} pairs");
            assert!(other_state.is_equal(&state), "{num_threads} threads, {max_in_flight_body_pairs} pairs");
        }
    }
}

/// Without this, a test with many threads can run on one and still pass.
#[test]
fn the_jobs_of_the_tests_have_their_threads() {
    for num_threads in [2, 13] {
        let jobs = scene::jobs(num_threads);
        let running = Arc::new(AtomicU32::new(0));
        let all_ran_at_once = Arc::new(AtomicU32::new(0));
        let barrier = Barrier::new(&jobs);
        let counters = (running.clone(), all_ran_at_once.clone());
        barrier.create_jobs("Meet", num_threads, 0, move |_| {
            let (running, all_ran_at_once) = counters;
            running.fetch_add(1, Relaxed);
            let start = Instant::now();
            while running.load(Relaxed) < num_threads as u32 {
                if start.elapsed() > Duration::from_secs(10) {
                    return;
                }
                std::thread::yield_now();
            }
            all_ran_at_once.fetch_add(1, Relaxed);
        });
        assert!(barrier.wait().is_ok());
        assert_eq!(all_ran_at_once.load(Relaxed), num_threads as u32);
    }
}
