// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the profiler says about a step. One test, because there is one profiler for the whole process.
#![cfg(all(feature = "profile", not(loom), not(target_family = "wasm")))]

use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_core::profiler::{self, ProfileFrame, ProfileSample};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::soft_body::{SoftBodyCreationSettings, SoftBodySharedSettings};
use rustyjolt_physics::*;
use std::sync::Arc;

const NUM_STEPS: usize = 30;

/// Boxes that fall on others, a chain of two and a soft body. Gives the state at the end and the profile of the steps.
fn run(num_workers: usize, is_measured: bool) -> (Vec<u8>, Vec<ProfileFrame>) {
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 100,
        num_body_mutexes: 0,
        max_body_pairs: 1000,
        max_contact_constraints: 1000,
        broad_phase_layer_interface: Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1)),
        object_vs_broad_phase_layer_filter: Arc::new(()),
        object_layer_pair_filter: Arc::new(()),
    })
    .unwrap();
    let interface = system.get_body_interface();
    let shape: Shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    let add = |x: Real, y: Real, motion| {
        let settings =
            BodyCreationSettings::new(shape.clone(), RVec3::new(x, y, 0.0), Quat::identity(), motion, ObjectLayer(0));
        interface.create_and_add_body(&settings, EActivation::Activate).unwrap()
    };
    let columns: Vec<_> = (0..20)
        .map(|i| {
            let x = 2.0 * i as Real;
            add(x, 0.0, EMotionType::Static);
            [add(x, 1.05, EMotionType::Dynamic), add(x, 2.1, EMotionType::Dynamic)]
        })
        .collect();
    let settings = DistanceConstraintSettings {
        point1: RVec3::new(0.0, 2.1, 0.0),
        point2: RVec3::new(2.0, 2.1, 0.0),
        ..Default::default()
    };
    let constraint = interface.create_constraint(&settings, columns[0][1], columns[1][1]).unwrap();
    system.add_constraint(constraint);
    let cube = Arc::new(SoftBodySharedSettings::create_cube(3, 0.5).unwrap());
    let position = RVec3::new(0.0, 4.0, 0.0);
    let settings = SoftBodyCreationSettings::new(cube, position, Quat::identity(), ObjectLayer(0));
    interface.create_and_add_soft_body(&settings, EActivation::Activate).unwrap();

    let pool = JobSystemThreadPool::new(Some(num_workers)).unwrap();
    if is_measured {
        profiler::start();
    }
    let step = |_| {
        assert_eq!(system.update(1.0 / 60.0, 1, &pool.job_system()), EPhysicsUpdateError::NONE);
        profiler::next_frame()
    };
    let frames = (0..NUM_STEPS).map(step).collect();
    profiler::stop();
    let mut state = StateRecorder::default();
    system.save_state(&mut state, EStateRecorderState::ALL, None).unwrap();
    (state.get_data().to_vec(), frames)
}

/// Each sample is in the one that has one depth less.
fn check_nesting(samples: &[ProfileSample]) {
    let mut open: Vec<&ProfileSample> = Vec::new();
    for sample in samples {
        assert!(sample.depth as usize <= open.len(), "{sample:?}");
        open.truncate(sample.depth as usize);
        if let Some(parent) = open.last() {
            assert!(parent.start <= sample.start && sample.end <= parent.end, "{sample:?} in {parent:?}");
        }
        open.push(sample);
    }
}

#[test]
fn a_step_is_measured_and_does_not_change() {
    let (expected, frames) = run(0, false);
    assert!(frames.iter().all(|frame| frame.threads.is_empty()));
    for num_workers in [0, 1, 7] {
        let (state, frames) = run(num_workers, true);
        assert!(state == expected, "{num_workers} workers");
        for frame in &frames {
            let samples = || frame.threads.iter().flat_map(|thread| &thread.samples);
            let count = |name| samples().filter(|sample| sample.name == name).count();
            for name in [
                "PhysicsSystem::Update",
                "Build Jobs",
                "JobSystemWithBarrier::WaitForJobs",
                // Jobs
                "FinalizeIslands",
                "SoftBodyPrepare",
                "IslandBuilder::Finalize",
                "BroadPhaseQuadTree::FrameSync",
            ] {
                assert_eq!(count(name), 1, "{name}");
            }
            for name in [
                "FindCollisions",
                "SolveVelocityConstraints",
                "BroadPhaseQuadTree::FindCollidingPairs",
                "ConstraintManager::sSolveVelocityConstraints",
                "ConstraintManager::sSolvePositionConstraints",
                "Check Sleeping",
                "SoftBodyMotionProperties::ApplyEdgeConstraints",
            ] {
                assert!(count(name) > 0, "{name}");
            }
            let update = samples().find(|sample| sample.name == "PhysicsSystem::Update").unwrap();
            assert_eq!(update.depth, 0);
            for thread in &frame.threads {
                assert_eq!(thread.num_lost, 0);
                check_nesting(&thread.samples);
            }
            assert!(samples().all(|sample| update.start <= sample.start && sample.start <= update.end));
        }
        let names: Vec<_> = frames.iter().flat_map(|frame| &frame.threads).map(|thread| &thread.name).collect();
        assert_eq!(names.iter().any(|name| name.starts_with("Worker")), num_workers > 0);
    }
}
