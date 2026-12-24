// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Updates with constraints of the user. A panic in a callback ends the update, comes to the caller and leaves a world
//! that works.

#[path = "common/scene.rs"]
#[allow(dead_code)] // Only the world
mod scene;

use rustyjolt_core::sync::{AtomicBool, AtomicU32, Ordering::Relaxed};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use std::io::Result;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, Weak};
use std::time::Duration;

/// Where a callback panics. Each call of [`call`](Self::call) with this place panics.
#[derive(Default)]
struct Bomb {
    place: AtomicU32,
    /// Only the first call panics, after a time in which the other threads do all other work.
    is_slow: AtomicBool,
    num_resets: AtomicU32,
}

impl Bomb {
    fn call(&self, place: Place) {
        if self.place.load(Relaxed) == place as u32 {
            if self.is_slow.load(Relaxed) {
                self.place.store(Place::None as u32, Relaxed);
                std::thread::sleep(Duration::from_millis(50));
            }
            panic!("a panic of the test");
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum Place {
    None,
    StepListener,
    BodyDeactivated,
    IsActive,
    BuildIslands,
    BuildIslandSplits,
    SetupVelocity,
    WarmStart,
    SolveVelocity,
    SolvePosition,
}

struct Listener(Arc<Bomb>);

impl PhysicsStepListener for Listener {
    fn on_step(&self, context: &StepListenerContext) {
        if !context.is_first_step {
            self.0.call(Place::StepListener);
        }
    }
}

impl BodyActivationListener for Listener {
    fn on_body_activated(&self, _: BodyID, _: u64) {}

    fn on_body_deactivated(&self, _: BodyID, _: u64) {
        self.0.call(Place::BodyDeactivated);
    }
}

/// Makes the velocities of two bodies more equal, so the result depends on the order of the constraints. It panics again
/// in the clean-up after its own panic.
struct Link {
    base: ConstraintBase,
    bodies: [BodyID; 2],
    bomb: Arc<Bomb>,
}

impl Constraint for Link {
    fn base(&self) -> &ConstraintBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ConstraintBase {
        &mut self.base
    }

    fn get_sub_type(&self) -> EConstraintSubType {
        EConstraintSubType::User1
    }

    fn notify_shape_changed(&mut self, _: BodyID, _: Vec3) {}

    fn reset_warm_start(&mut self) {
        self.bomb.num_resets.fetch_add(1, Relaxed);
        self.bomb.call(Place::WarmStart);
    }

    fn is_active(&self, bodies: Bodies) -> bool {
        self.bomb.call(Place::IsActive);
        bodies.try_get(self.bodies[0]).is_some_and(BodyRef::is_active)
    }

    fn setup_velocity_constraint(&mut self, _: Bodies, _: f32) {
        self.bomb.call(Place::SetupVelocity);
    }

    fn warm_start_velocity_constraint(&mut self, _: Bodies, _: f32) {
        self.bomb.call(Place::WarmStart);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, _: f32) -> bool {
        self.bomb.call(Place::SolveVelocity);
        let [body1, body2] = self.bodies.map(|id| bodies.get_step(id.get_index()));
        let (v1, v2) = (body1.get_linear_velocity(), body2.get_linear_velocity());
        let change = 0.3 * (v2 - v1);
        body1.set_linear_velocity(v1 + change);
        body2.set_linear_velocity(v2 - change);
        change != Vec3::zero()
    }

    fn solve_position_constraint(&mut self, _: Bodies, _: f32, _: f32) -> bool {
        self.bomb.call(Place::SolvePosition);
        true
    }

    fn build_islands(&self, builder: &IslandBuilder, bodies: Bodies, active_bodies: &ActiveBodies) -> u32 {
        self.bomb.call(Place::BuildIslands);
        // An active body would not go to sleep
        self.bodies
            .iter()
            .filter(|id| !bodies.get(id.get_index()).is_active())
            .for_each(|&id| active_bodies.activate(bodies, &[id]));
        let [first, second] = self.bodies.map(|id| bodies.get(id.get_index()).get_index_in_active_bodies_internal());
        builder.link_bodies(first, second);
        first.min(second)
    }

    fn build_island_splits(&self, bodies: Bodies, masks: &SplitMasks) -> u32 {
        self.bomb.call(Place::BuildIslandSplits);
        let [first, second] = self.bodies.map(|id| bodies.get(id.get_index()).get_index_in_active_bodies_internal());
        masks.assign_split(Some(first), Some(second))
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        unreachable!("nobody asks for it")
    }
}

/// A chain of 200 bodies, which is a large island, and 100 bodies in islands of two.
fn world(bomb: &Arc<Bomb>) -> (PhysicsSystem, Vec<BodyID>) {
    let system = scene::system([300, 100, 100]);
    system.set_gravity(Vec3::zero());
    let shape: Shape = SphereShape::new(0.5, None).unwrap().into();
    let ids: Vec<_> = (0..300)
        .map(|i| {
            let (position, motion_type) = (RVec3::new((3 * i) as Real, 0.0, 0.0), EMotionType::Dynamic);
            let settings =
                BodyCreationSettings::new(shape.clone(), position, Quat::identity(), motion_type, ObjectLayer(1));
            system.get_body_interface().create_and_add_body(&settings, EActivation::Activate).unwrap()
        })
        .collect();
    let link = |i: usize| {
        let base = ConstraintBase::new(&ConstraintSettingsBase::default());
        Box::new(Link { base, bodies: [ids[i], ids[i + 1]], bomb: bomb.clone() }) as Box<dyn Constraint>
    };
    system.add_constraints((0..199).chain((200..300).step_by(2)).map(link).collect());
    let listener = Arc::new(Listener(bomb.clone()));
    system.add_step_listener(listener.clone());
    system.set_body_activation_listener(Some(listener));
    (system, ids)
}

#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn the_world_works_after_a_panic() {
    use Place::*;
    for num_threads in [1, 4, 13] {
        let jobs = scene::jobs(num_threads);
        let bomb = Arc::new(Bomb::default());
        let (system, ids) = world(&bomb);
        for place in [
            StepListener,
            BodyDeactivated,
            IsActive,
            BuildIslands,
            BuildIslandSplits,
            SetupVelocity,
            WarmStart,
            SolveVelocity,
            SolvePosition,
        ] {
            let update = |delta_time| system.update(delta_time, 2, &jobs);
            bomb.place.store(place as u32, Relaxed);
            // After half a second the bodies want to sleep
            let panic = catch_unwind(AssertUnwindSafe(|| (0..100).for_each(|_| assert_eq!(update(0.02).0, 0))));
            let message = panic.expect_err("the callback was called");
            assert_eq!(message.downcast_ref(), Some(&"a panic of the test"));
            bomb.place.store(None as u32, Relaxed);

            assert_eq!(bomb.num_resets.swap(0, Relaxed), 249, "{place:?}");
            assert_eq!(system.get_num_bodies(), 300);
            assert_eq!(system.get_constraints().len(), 249);
            // All bodies move, then all sleep
            system.get_body_interface().activate_bodies(&ids);
            ids.iter().for_each(|&id| system.get_body_interface().set_linear_velocity(id, Vec3::new(0.0, 1.0, 0.0)));
            let before = system.get_body_interface().get_position(ids[250]);
            (0..100).for_each(|_| assert_eq!(update(0.02).0, 0));
            let after = system.get_body_interface().get_position(ids[250]);
            assert!((after - before).length() > 1.0, "{place:?}");
            assert_eq!(system.get_num_active_bodies(EBodyType::RigidBody), 300);
            ids.iter().for_each(|&id| system.get_body_interface().set_linear_velocity(id, Vec3::zero()));
            (0..100).for_each(|_| assert_eq!(update(0.02).0, 0));
            assert_eq!(system.get_num_active_bodies(EBodyType::RigidBody), 0, "{place:?}");
            system.get_body_interface().activate_bodies(&ids);
        }
    }
}

/// The other threads wait for the batch of the large island that panics. They must stop.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn a_panic_in_a_batch_ends_the_update() {
    let bomb = Arc::new(Bomb::default());
    bomb.is_slow.store(true, Relaxed);
    let (system, _) = world(&bomb);
    let jobs = scene::jobs(4);
    for place in [Place::WarmStart, Place::SolveVelocity, Place::SolvePosition] {
        bomb.place.store(place as u32, Relaxed);
        catch_unwind(AssertUnwindSafe(|| system.update(0.01, 1, &jobs))).unwrap_err();
        assert_eq!(system.update(0.01, 1, &jobs), EPhysicsUpdateError::NONE);
    }
}

#[test]
fn the_solver_does_not_depend_on_threads() {
    let run = |num_threads| {
        let (system, ids) = world(&Arc::default());
        for (i, &id) in ids.iter().enumerate() {
            let velocity = Vec3::new(0.0, (i * 37 % 100) as f32, (i * 61 % 100) as f32);
            system.get_body_interface().set_linear_velocity(id, velocity);
        }
        let jobs = scene::jobs(num_threads);
        (0..20).for_each(|_| assert_eq!(system.update(0.02, 2, &jobs).0, 0));
        let mut state = StateRecorder::default();
        system.save_state(&mut state, EStateRecorderState::ALL, None).unwrap();
        state
    };
    let first = run(1);
    for num_threads in [2, 4, 13] {
        assert!(run(num_threads).is_equal(&first), "{num_threads} threads");
    }
}

/// A function that locks would wait forever, so it panics.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn a_locking_call_in_a_step_panics() {
    struct Calls(Arc<PhysicsSystem>, BodyID);

    impl PhysicsStepListener for Calls {
        fn on_step(&self, context: &StepListenerContext) {
            assert_eq!(context.gravity, self.0.get_gravity());
            self.0.get_body_interface().activate_body(self.1);
        }
    }

    let system = Arc::new(scene::system([1, 1, 1]));
    let listener: Arc<dyn PhysicsStepListener> = Arc::new(Calls(system.clone(), BodyID::new(0)));
    system.add_step_listener(listener.clone());
    let jobs = scene::jobs(2);
    let panic = catch_unwind(AssertUnwindSafe(|| system.update(0.1, 1, &jobs))).unwrap_err();
    assert!(panic.downcast_ref::<String>().unwrap().contains("use the context of the callback"));
    system.remove_step_listener(&listener);
    assert_eq!(system.update(0.1, 1, &jobs), EPhysicsUpdateError::NONE);
}

/// An update waits for the lock of a body, so a thread that has it must not wait for the update.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn a_call_that_waits_for_an_update_with_a_locked_body_panics() {
    let (system, ids) = world(&Arc::default());
    let jobs = scene::jobs(1);
    let mut state = StateRecorder::default();
    let listener: Arc<dyn PhysicsStepListener> = Arc::new(Listener(Arc::default()));
    let mut calls: [Box<dyn FnMut()>; 6] = [
        Box::new(|| system.add_step_listener(listener.clone())),
        Box::new(|| system.remove_step_listener(&listener)),
        Box::new(|| system.optimize_broad_phase().unwrap()),
        Box::new(|| system.save_state(&mut StateRecorder::default(), EStateRecorderState::GLOBAL, None).unwrap()),
        Box::new(|| system.restore_state(&mut state, None).unwrap()),
        Box::new(|| assert_eq!(system.update(0.0, 1, &jobs), EPhysicsUpdateError::NONE)),
    ];
    let _lock = system.get_body_lock_interface().read(ids[0]);
    for call in &mut calls {
        let panic = catch_unwind(AssertUnwindSafe(call)).unwrap_err();
        assert!(panic.downcast_ref::<String>().unwrap().contains("which can cause a deadlock"));
    }
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn other_threads_wait_for_the_update() {
    let (system, ids) = world(&Arc::default());
    // Bodies that move give the broad phase a new tree in each update
    ids.iter().for_each(|&id| system.get_body_interface().set_linear_velocity(id, Vec3::new(0.0, 100.0, 0.0)));
    let jobs = scene::jobs(2);
    let is_done = AtomicBool::new(false);
    std::thread::scope(|scope| {
        scope.spawn(|| {
            while !is_done.load(Relaxed) {
                system.optimize_broad_phase().unwrap();
            }
        });
        scope.spawn(|| {
            while !is_done.load(Relaxed) {
                let mut state = StateRecorder::default();
                system.save_state(&mut state, EStateRecorderState::ALL, None).unwrap();
                system.restore_state(&mut state, None).unwrap();
            }
        });
        let updates = || (0..200).for_each(|_| assert_eq!(system.update(0.001, 1, &jobs), EPhysicsUpdateError::NONE));
        let result = catch_unwind(AssertUnwindSafe(updates));
        is_done.store(true, Relaxed);
        result.unwrap();
    });
}

/// The `drop` of a listener that is replaced in a step can use the system.
#[test]
fn a_replaced_listener_is_dropped_after_the_locks() {
    struct Old(Weak<PhysicsSystem>, Arc<AtomicU32>);

    impl ContactListener for Old {}

    impl BodyActivationListener for Old {
        fn on_body_activated(&self, _: BodyID, _: u64) {}
        fn on_body_deactivated(&self, _: BodyID, _: u64) {}
    }

    impl Drop for Old {
        fn drop(&mut self) {
            let system = self.0.upgrade().unwrap();
            system.get_body_interface().get_position(BodyID::new(0));
            system.optimize_broad_phase().unwrap();
            self.1.fetch_add(1, Relaxed);
        }
    }

    struct Replace(Weak<PhysicsSystem>);

    impl PhysicsStepListener for Replace {
        fn on_step(&self, _: &StepListenerContext) {
            let system = self.0.upgrade().unwrap();
            system.set_contact_listener(None);
            system.set_body_activation_listener(None);
        }
    }

    let system = Arc::new(scene::system([1, 1, 1]));
    let num_dropped = Arc::new(AtomicU32::new(0));
    system.set_contact_listener(Some(Arc::new(Old(Arc::downgrade(&system), num_dropped.clone()))));
    system.set_body_activation_listener(Some(Arc::new(Old(Arc::downgrade(&system), num_dropped.clone()))));
    system.add_step_listener(Arc::new(Replace(Arc::downgrade(&system))));
    assert_eq!(system.update(0.1, 1, &scene::jobs(2)), EPhysicsUpdateError::NONE);
    assert_eq!(num_dropped.load(Relaxed), 2);
}

/// Calls a function for each hit of a query.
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

/// An update waits for the end of the query, so the query must not wait for the update.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn a_collector_does_not_wait_for_an_update() {
    let (system, ids) = world(&Arc::default());
    let jobs = scene::jobs(2);
    let bounds = system.get_body_interface().get_transformed_shape(ids[0]).get_world_space_bounds();
    let query = |f: &mut dyn FnMut()| {
        let query = system.get_broad_phase_query();
        query.collide_aabox(&bounds, &mut Call(f), &(), &());
    };
    let update = || assert_eq!(system.update(0.001, 1, &jobs), EPhysicsUpdateError::NONE);
    let listener: Arc<dyn PhysicsStepListener> = Arc::new(Listener(Arc::default()));
    let mut num_hits = 0;
    std::thread::scope(|scope| {
        query(&mut || {
            num_hits += 1;
            // The second one waits for this query
            scope.spawn(|| (0..3).for_each(|_| update()));
            std::thread::sleep(Duration::from_millis(50));
            system.add_step_listener(listener.clone());
            system.remove_step_listener(&listener);
        })
    });
    assert_eq!(num_hits, 1);

    let mut state = StateRecorder::default();
    let mut calls: [Box<dyn FnMut()>; 4] = [
        Box::new(update),
        Box::new(|| system.optimize_broad_phase().unwrap()),
        Box::new(|| system.save_state(&mut StateRecorder::default(), EStateRecorderState::GLOBAL, None).unwrap()),
        Box::new(|| system.restore_state(&mut state, None).unwrap()),
    ];
    for call in &mut calls {
        let panic = catch_unwind(AssertUnwindSafe(|| query(call))).unwrap_err();
        assert!(panic.downcast_ref::<String>().unwrap().contains("waits for the end of all queries"));
    }
    update();
}
