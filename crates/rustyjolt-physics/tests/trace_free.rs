// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Scenes for the parts of a step without the contacts against the traces of C++, for each number of threads.

#[path = "common/scene.rs"]
mod scene;

use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use rustyjolt_testkit::Trace;
use std::io::Write;

fn check(name: &str) {
    let golden = Trace::load(name);
    for num_threads in [1, 2, 4, 13] {
        if let Err(error) = golden.compare(&scene::trace(name, num_threads, &golden)) {
            panic!("{name} with {num_threads} threads: {error}");
        }
    }
}

#[test]
fn free_fall() {
    check("FreeFall");
}

#[test]
fn step_listeners() {
    check("StepListeners");
}

#[test]
fn sleep_wake_free() {
    check("SleepWakeFree");
}

/// A world of bodies that turn and fall without contacts.
fn falling_bodies() -> PhysicsSystem {
    let system = scene::system([1000, 100, 100]);
    let shape: Shape = BoxShape::new(Vec3::new(0.5, 0.3, 0.2), 0.05, None).unwrap().into();
    for i in 0..300 {
        let position = RVec3::new((3 * (i % 20)) as Real, (3 * (i / 20)) as Real, 0.0);
        let (rotation, layer) = (Quat::identity(), ObjectLayer(1));
        let mut settings = BodyCreationSettings::new(shape.clone(), position, rotation, EMotionType::Dynamic, layer);
        settings.angular_velocity = Vec3::new(1.0, 0.1 * i as f32, -2.0);
        settings.apply_gyroscopic_force = i % 2 == 0;
        settings.allow_sleeping = i % 3 != 0;
        system.get_body_interface().create_and_add_body(&settings, EActivation::Activate).unwrap();
    }
    system
}

fn state(system: &PhysicsSystem) -> StateRecorder {
    let mut state = StateRecorder::default();
    system.save_state(&mut state, EStateRecorderState::ALL, None).unwrap();
    state
}

#[test]
fn collision_steps_do_not_depend_on_threads() {
    let run = |num_threads, steps_per_update: u32| {
        let (system, jobs) = (falling_bodies(), scene::jobs(num_threads));
        for _ in 0..24 / steps_per_update {
            let delta_time = steps_per_update as f32 / 64.0; // Exact, so that each step has the same time
            assert_eq!(system.update(delta_time, steps_per_update, &jobs), EPhysicsUpdateError::NONE);
        }
        system
    };
    for steps_per_update in [1, 2, 4] {
        let first = state(&run(1, steps_per_update));
        for num_threads in [2, 4, 13] {
            assert!(state(&run(num_threads, steps_per_update)).is_equal(&first), "{num_threads} threads");
        }
    }
    // The bodies move the same in one update with 4 steps and in 4 updates. Only the test for sleep differs.
    let (one, four) = (run(4, 1), run(4, 4));
    for id in one.get_bodies() {
        let [a, b] = [&one, &four].map(|system| {
            let bodies = system.get_body_interface();
            (bodies.get_position_and_rotation(id), bodies.get_linear_and_angular_velocity(id))
        });
        assert_eq!(a, b);
    }
}

/// As in the sample `ChangeMotionType`: a body is active in the saved state and static when it comes back.
#[test]
fn restore_an_active_body_that_is_static_now() {
    let (system, jobs) = (falling_bodies(), scene::jobs(4));
    let step = || assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
    let (interface, ids) = (system.get_body_interface(), &system.get_bodies()[..100]);
    // `Activate` would start the time until sleep again
    let set = |motion_type| {
        ids.iter().for_each(|&id| interface.set_motion_type(id, motion_type, EActivation::DontActivate));
    };
    (0..10).for_each(|_| step());
    let mut start = state(&system);
    (0..10).for_each(|_| step());
    let end = state(&system);

    set(EMotionType::Static);
    assert!(!interface.is_active(ids[0]));
    system.restore_state(&mut start, None).unwrap();
    assert!(interface.is_active(ids[0]) && state(&system).is_equal(&start));
    // The validation has the same rule
    start.rewind();
    start.is_validating = true;
    system.restore_state(&mut start, None).unwrap();
    set(EMotionType::Dynamic);
    (0..10).for_each(|_| step());
    assert!(state(&system).is_equal(&end));

    // One body. It stays static and active, and does not move
    let mut one = StateRecorder::default();
    system.save_body_state(ids[0], &mut one).unwrap();
    set(EMotionType::Static);
    system.restore_body_state(ids[0], &mut one).unwrap();
    let position = interface.get_position(ids[0]);
    (0..100).for_each(|_| step());
    assert_eq!(interface.get_position(ids[0]), position);
    interface.remove_body(ids[0]);
    interface.destroy_body(ids[0]);
    step();
}

/// C++ has no motion properties to activate, a null pointer.
#[test]
fn a_body_that_is_always_static_cannot_be_active() {
    let system = scene::system([1, 1, 1]);
    let shape: Shape = SphereShape::new(1.0, None).unwrap().into();
    let settings =
        BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), EMotionType::Static, ObjectLayer(0));
    let id = system.get_body_interface().create_and_add_body(&settings, EActivation::DontActivate).unwrap();
    let mut saved = StateRecorder::default();
    system.save_body_state(id, &mut saved).unwrap();
    let mut active = StateRecorder::default();
    active.write_all(&[1]).unwrap();
    active.write_all(&saved.get_data()[1..]).unwrap();
    system.restore_body_state(id, &mut active).unwrap_err();
    assert!(!system.get_body_interface().is_active(id));
}

#[test]
fn restore_state_continues_the_same_simulation() {
    let (system, jobs) = (falling_bodies(), scene::jobs(4));
    let step = || assert_eq!(system.update(1.0 / 60.0, 1, &jobs), EPhysicsUpdateError::NONE);
    (0..10).for_each(|_| step());
    let mut start = state(&system);
    (0..10).for_each(|_| step());
    let mut end = state(&system);
    let bounds = system.get_bounds();

    system.set_gravity(Vec3::zero());
    system.get_body_interface().deactivate_bodies(&system.get_bodies()[..100]);
    system.restore_state(&mut start, None).unwrap();
    assert!(state(&system).is_equal(&start));
    (0..10).for_each(|_| step());
    assert!(state(&system).is_equal(&end));
    assert_eq!((system.get_bounds().min, system.get_bounds().max), (bounds.min, bounds.max));

    // The validation passes for the same state and names a difference
    end.is_validating = true;
    system.restore_state(&mut end, None).unwrap();
    step();
    end.rewind();
    system.restore_state(&mut end, None).unwrap_err();

    // One body
    let id = system.get_bodies()[7];
    let mut one = StateRecorder::default();
    system.save_body_state(id, &mut one).unwrap();
    let position = system.get_body_interface().get_position(id);
    system.get_body_interface().set_position(id, RVec3::new(0.0, 999.0, 0.0), EActivation::DontActivate);
    system.restore_body_state(id, &mut one).unwrap();
    assert_eq!(system.get_body_interface().get_position(id), position);
    assert!(system.restore_body_state(BodyID::new(999), &mut one).is_err());
    assert!(system.restore_body_state(id, &mut StateRecorder::default()).is_err());
}

/// The delta time of the last step (for the warm start) and the sleep timers are part of the state.
#[test]
fn restore_state_goes_to_sleep_like_the_first_run() {
    let (system, jobs) = (scene::system([3, 10, 10]), scene::jobs(1));
    let bodies = system.get_body_interface();
    let [_, _, top] = [(-1.0, 0), (0.5, 1), (1.5, 1)].map(|(y, layer)| {
        let shape = BoxShape::new(Vec3::replicate(if layer == 0 { 1.0 } else { 0.5 }), 0.05, None).unwrap();
        let motion = if layer == 0 { EMotionType::Static } else { EMotionType::Dynamic };
        let (position, rotation) = (RVec3::new(0.0, y, 0.0), Quat::identity());
        let settings = BodyCreationSettings::new(shape, position, rotation, motion, ObjectLayer(layer));
        bodies.create_and_add_body(&settings, EActivation::Activate).unwrap()
    });
    let step = |delta_time| assert_eq!(system.update(delta_time, 1, &jobs), EPhysicsUpdateError::NONE);
    let run = || -> Vec<StateRecorder> { (0..30).map(|_| (step(1.0 / 60.0), state(&system)).1).collect() };

    (0..20).for_each(|_| step(1.0 / 60.0));
    let mut start = state(&system);
    assert_eq!(system.get_num_active_bodies(EBodyType::RigidBody), 2);
    let first = run();
    assert_eq!(system.get_num_active_bodies(EBodyType::RigidBody), 0);

    // Another delta time, and a push that starts the sleep timer again
    bodies.set_linear_velocity(top, Vec3::new(1.0, 0.0, 0.0));
    (0..30).for_each(|_| step(1.0 / 240.0));
    system.restore_state(&mut start, None).unwrap();
    for (i, (first, again)) in first.iter().zip(run()).enumerate() {
        assert!(again.is_equal(first), "step {i}");
    }
}

#[test]
fn an_update_without_time_or_bodies_changes_nothing() {
    let (system, jobs) = (falling_bodies(), scene::jobs(2));
    let start = state(&system);
    assert_eq!(system.update(0.0, 1, &jobs), EPhysicsUpdateError::NONE);
    assert!(state(&system).is_equal(&start));
    system.get_body_interface().deactivate_bodies(&system.get_bodies());
    let start = state(&system);
    assert_eq!(system.update(0.1, 2, &jobs), EPhysicsUpdateError::NONE);
    assert!(state(&system).is_equal(&start));
}

/// A job collects at most 512 bodies before it puts them to sleep.
#[test]
fn many_islands_sleep_in_one_step() {
    let (system, jobs) = (scene::system([1000, 100, 100]), scene::jobs(1));
    system.set_gravity(Vec3::zero());
    let shape: Shape = SphereShape::new(0.5, None).unwrap().into();
    for i in 0..1000 {
        let (position, layer) = (RVec3::new(3.0 * i as Real, 0.0, 0.0), ObjectLayer(1));
        let settings =
            BodyCreationSettings::new(shape.clone(), position, Quat::identity(), EMotionType::Dynamic, layer);
        system.get_body_interface().create_and_add_body(&settings, EActivation::Activate).unwrap();
    }
    assert_eq!(system.update(0.25, 1, &jobs), EPhysicsUpdateError::NONE);
    assert_eq!(system.get_num_active_bodies(EBodyType::RigidBody), 1000);
    assert_eq!(system.update(0.25, 1, &jobs), EPhysicsUpdateError::NONE);
    assert_eq!(system.get_num_active_bodies(EBodyType::RigidBody), 0);
}

#[test]
fn wrong_limits_are_errors() {
    let settings = |max_bodies, num_body_mutexes| PhysicsSystemSettings {
        max_bodies,
        num_body_mutexes,
        max_body_pairs: 0,
        max_contact_constraints: 0,
        broad_phase_layer_interface: std::sync::Arc::new(scene::Layers),
        object_vs_broad_phase_layer_filter: std::sync::Arc::new(()),
        object_layer_pair_filter: std::sync::Arc::new(()),
    };
    let new = |max_bodies, num_body_mutexes| PhysicsSystem::new(settings(max_bodies, num_body_mutexes)).err();
    assert_eq!(new(0, 0), Some(InitError::MaxBodies));
    assert_eq!(new(PhysicsSystem::MAX_BODIES_LIMIT + 1, 0), Some(InitError::MaxBodies));
    assert_eq!(new(1, 3), Some(InitError::NumBodyMutexes));
    assert_eq!(new(1, 128), Some(InitError::NumBodyMutexes));
    assert_eq!(new(1, 64), None);
}
