// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `MultithreadedTests.cpp`: adds and removes bodies and ragdolls and casts rays from other threads while the
//! simulation runs.
#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))] // `Real` is `f32`

use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::{broad_phase_layers, layers};
use rustyjolt_core::sync::{AtomicBool, Ordering::Relaxed};
use rustyjolt_core::{Barrier, JobSystem};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

// A ragdoll that is a vertical chain of capsules with hinges
const NUM_RAGDOLL_PARTS: usize = 5;
const CAPSULE_HALF_HEIGHT: f32 = 0.2;
const CAPSULE_RADIUS: f32 = 0.1;
/// A small gap, so that the capsules do not collide in the rest pose.
const CAPSULE_SPACING: f32 = 2.0 * (CAPSULE_HALF_HEIGHT + CAPSULE_RADIUS) + 0.1;

const MAX_BOXES: usize = if cfg!(debug_assertions) { 50 } else { 500 };
const MAX_RAGDOLLS: usize = if cfg!(debug_assertions) { 5 } else { 25 };

fn create_capsule_chain() -> RagdollSettings {
    let mut skeleton = Skeleton::default();
    skeleton.add_joint_with_parent("Part0", -1);
    for p in 1..NUM_RAGDOLL_PARTS {
        skeleton.add_joint_with_parent(&format!("Part{p}"), p as i32 - 1);
    }

    let mut settings = RagdollSettings::default();
    settings.skeleton = Some(Arc::new(skeleton));
    for p in 0..NUM_RAGDOLL_PARTS {
        let shape = CapsuleShape::new(CAPSULE_HALF_HEIGHT, CAPSULE_RADIUS, None).unwrap();
        let position = RVec3::new(0.0, (p as f32 * CAPSULE_SPACING).into(), 0.0);
        let body = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, layers::MOVING);
        let to_parent = (p > 0).then(|| {
            // To the previous capsule with a hinge
            let mut hinge = HingeConstraintSettings::default();
            hinge.point1 = RVec3::new(0.0, ((p as f32 - 0.5) * CAPSULE_SPACING).into(), 0.0);
            hinge.point2 = hinge.point1;
            (hinge.hinge_axis1, hinge.hinge_axis2) = (Vec3::axis_z(), Vec3::axis_z());
            (hinge.normal_axis1, hinge.normal_axis2) = (Vec3::axis_x(), Vec3::axis_x());
            (hinge.limits_min, hinge.limits_max) = (-0.5 * JPH_PI, 0.5 * JPH_PI);
            Arc::new(hinge) as Arc<dyn TwoBodyConstraintSettings>
        });
        settings.parts.push(Part { body, to_parent });
    }

    assert!(settings.stabilize());
    settings.calculate_body_index_to_constraint_index();
    settings.calculate_constraint_index_to_body_idx_pair();
    settings
}

/// Runs `function` as a job and waits for it, or on this thread.
fn execute(
    jobs: &Arc<dyn JobSystem>,
    random: &mut Random,
    name: &'static str,
    function: impl FnOnce() + Send + 'static,
) {
    if random.range(0.0, 1.0) < 0.5 {
        let barrier = Barrier::new(jobs);
        let job = barrier.create_job(name, 0, move |_| function());
        // `wait` at once would let this thread do the job itself
        while !job.is_done() {
            std::thread::sleep(Duration::from_millis(1));
        }
        barrier.wait().unwrap();
    } else {
        function();
    }
}

fn pick(random: &mut Random, length: usize) -> usize {
    random.bits() as usize % length
}

fn spawn_boxes(system: &Arc<PhysicsSystem>, jobs: &Arc<dyn JobSystem>, is_quitting: &AtomicBool) {
    let mut random = Random::new(1);
    let mut bodies = Vec::new();

    while !is_quitting.load(Relaxed) {
        if bodies.len() < MAX_BOXES {
            let position = RVec3::new(
                random.range(-5.0, 5.0).into(),
                (1.0 + random.range(0.0, 10.0)).into(),
                random.range(-5.0, 5.0).into(),
            );
            let orientation = Quat::random(|| random.bits());
            let velocity = Vec3::random(|| random.bits());
            let body_id = Arc::new(Mutex::new(BodyID::INVALID));
            let (s, id) = (system.clone(), body_id.clone());
            execute(jobs, &mut random, "AddBody", move || {
                let shape = BoxShape::new(Vec3::new(0.5, 0.2, 0.3), DEFAULT_CONVEX_RADIUS, None).unwrap();
                let mut settings =
                    BodyCreationSettings::new(shape, position, orientation, EMotionType::Dynamic, layers::MOVING);
                settings.linear_velocity = velocity;
                let interface = s.get_body_interface();
                if let Ok(body) = interface.create_body(&settings) {
                    interface.add_body(body, EActivation::Activate).unwrap();
                    *id.lock().unwrap() = body;
                }
            });
            let body_id = *body_id.lock().unwrap();
            if body_id.is_invalid() {
                break; // Out of bodies
            }

            let s = system.clone();
            execute(jobs, &mut random, "Remove/AddBody", move || {
                // Undo and redo the add for more races
                s.get_body_interface().remove_body(body_id);
                s.get_body_interface().add_body(body_id, EActivation::Activate).unwrap();
            });
            bodies.push(body_id);
        }

        if !bodies.is_empty() && random.range(0.0, 1.0) < 0.5 {
            let body_id = bodies.remove(pick(&mut random, bodies.len()));
            let s = system.clone();
            execute(jobs, &mut random, "Remove/DestroyBody", move || {
                s.get_body_interface().remove_body(body_id);
                s.get_body_interface().destroy_body(body_id);
            });
        }

        std::thread::sleep(Duration::from_millis(1));
    }

    for body_id in bodies {
        system.get_body_interface().remove_body(body_id);
        system.get_body_interface().destroy_body(body_id);
    }
}

fn spawn_ragdolls(system: &Arc<PhysicsSystem>, jobs: &Arc<dyn JobSystem>, is_quitting: &AtomicBool) {
    let mut random = Random::new(2);
    let settings = Arc::new(create_capsule_chain());

    // The rest pose
    let mut pose = SkeletonPose::default();
    pose.set_skeleton(settings.skeleton.clone().unwrap());
    let temp_ragdoll = settings.create_ragdoll(0, 0, system).unwrap();
    temp_ragdoll.get_pose(system, &mut pose);
    pose.calculate_joint_states();
    temp_ragdoll.destroy(system);

    let mut group_id = 1;
    let mut ragdolls: Vec<Arc<Mutex<Ragdoll>>> = Vec::new();
    let remove = |system: &PhysicsSystem, ragdoll: &Mutex<Ragdoll>| {
        ragdoll.lock().unwrap().remove_from_physics_system(system);
    };

    while !is_quitting.load(Relaxed) {
        if ragdolls.len() < MAX_RAGDOLLS {
            let Ok(mut ragdoll) = settings.create_ragdoll(group_id, 0, system) else { break }; // Out of bodies
            group_id += 1;

            // A random root
            pose.joints[0].rotation = Quat::random(|| random.bits());
            pose.root_offset = RVec3::new(
                random.range(-5.0, 5.0).into(),
                (1.0 + random.range(0.0, 10.0)).into(),
                random.range(-5.0, 5.0).into(),
            );
            pose.calculate_joint_matrices();

            ragdoll.set_pose(system, &pose);
            ragdoll.drive_to_pose_using_motors(system, &pose);

            let ragdoll = Arc::new(Mutex::new(ragdoll));
            let (s, r) = (system.clone(), ragdoll.clone());
            execute(jobs, &mut random, "Activate", move || {
                r.lock().unwrap().add_to_physics_system(&s, EActivation::Activate).unwrap();
            });

            let (s, r) = (system.clone(), ragdoll.clone());
            execute(jobs, &mut random, "Deactivate/Activate", move || {
                // Undo and redo the add for more races
                let mut ragdoll = r.lock().unwrap();
                ragdoll.remove_from_physics_system(&s);
                ragdoll.add_to_physics_system(&s, EActivation::Activate).unwrap();
            });

            ragdolls.push(ragdoll);
        }

        if !ragdolls.is_empty() && random.range(0.0, 1.0) < 0.1 {
            let ragdoll = ragdolls.remove(pick(&mut random, ragdolls.len()));
            let (s, r) = (system.clone(), ragdoll.clone());
            execute(jobs, &mut random, "Deactivate", move || remove(&s, &r));
            destroy(system, ragdoll);
        }

        std::thread::sleep(Duration::from_millis(1));
    }

    for ragdoll in ragdolls {
        remove(system, &ragdoll);
        destroy(system, ragdoll);
    }
}

/// C++ destroys a ragdoll with its last reference. The job that had one is done.
fn destroy(system: &PhysicsSystem, ragdoll: Arc<Mutex<Ragdoll>>) {
    let ragdoll = Arc::into_inner(ragdoll).expect("the jobs are done");
    ragdoll.into_inner().unwrap().destroy(system);
}

fn cast_rays(system: &Arc<PhysicsSystem>, jobs: &Arc<dyn JobSystem>, is_quitting: &AtomicBool) {
    let mut random = Random::new(3);

    while !is_quitting.load(Relaxed) {
        let mut point = || {
            let x = random.range(-5.0, 5.0);
            let y = random.range(0.0, 10.0);
            RVec3::new(x.into(), y.into(), random.range(-5.0, 5.0).into())
        };
        let (from, to) = (point(), point());
        let s = system.clone();
        execute(jobs, &mut random, "CastRay", move || {
            let ray = RRayCast { origin: from, direction: Vec3::from(to - from) };
            let hit = s.get_narrow_phase_query().cast_ray(
                &ray,
                1.0 + f32::EPSILON,
                &SpecifiedBroadPhaseLayerFilter(broad_phase_layers::MOVING),
                &SpecifiedObjectLayerFilter(layers::MOVING),
                &(),
            );
            let Some(hit) = hit else { return };
            // The surface normal at the hit
            let position = ray.get_point_on_ray(hit.fraction);
            let Some(lock) = s.get_body_lock_interface().read(hit.body_id) else { return };
            let body = lock.body();
            if body.is_in_broad_phase() {
                let inverse = body.get_inverse_center_of_mass_transform();
                let local = Vec3::from(inverse * position);
                let normal =
                    inverse.multiply_3x3_transposed(body.get_shape().get_surface_normal(hit.sub_shape_id2, local));
                assert!(normal.is_normalized(1.0e-3));
            }
        });
    }
}

#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
// CPP: MultithreadedTests::TestMultithreadedAddRemoveAndQuery
#[test]
fn test_multithreaded_add_remove_and_query() {
    // The contact constraints can run out, this does not matter here
    let context = PhysicsTestContext::with_limits(1.0 / 60.0, 1, 4, [2048, 4096, 4096]);
    context.create_floor();
    let jobs = context.jobs.clone();
    let delta_time = context.delta_time;
    let system = Arc::new(context.system);
    let is_quitting = AtomicBool::new(false);

    std::thread::scope(|scope| {
        let threads = [spawn_boxes, spawn_ragdolls, cast_rays].map(|function| {
            let (system, jobs, is_quitting) = (&system, &jobs, &is_quitting);
            scope.spawn(move || function(system, jobs, is_quitting))
        });

        // In real time for 2 seconds, or the simulation is much faster than the threads that add objects
        let start = Instant::now();
        for step in 1..=120_u32 {
            let _ = system.update(delta_time, 1, &jobs);
            let end = start + Duration::from_secs_f32(step as f32 * delta_time);
            std::thread::sleep(end.saturating_duration_since(Instant::now()));
        }

        is_quitting.store(true, Relaxed);
        threads.into_iter().for_each(|thread| thread.join().unwrap());
    });

    // Only the floor remains
    assert_eq!(system.get_num_bodies(), 1);
    assert!(system.get_constraints().is_empty());
}
