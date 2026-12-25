// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The jobs for the soft bodies, after the rigid bodies.

use super::step_world::{Step, StepWorld};
use crate::soft_body::{CollisionSearch, EStatus, SoftBodyUpdate};
use crate::*;
use rustyjolt_core::{JobScope, quick_sort};
use std::sync::Arc;
use std::thread;

/// How many bodies the last job changes in the broad phase and puts to sleep at once.
const BODIES_BATCH: usize = 64;

/// The job that makes the other jobs, if a soft body is active. C++: `JobSoftBodyPrepare`.
pub fn prepare(world: &Arc<StepWorld>, step: &Step, scope: &JobScope) {
    profile!("PhysicsSystem::JobSoftBodyPrepare");
    let jobs = &step.jobs;
    let mut ids = world.active_bodies().get_active_bodies(EBodyType::SoftBody);
    if ids.is_empty() {
        if !step.is_last {
            jobs.start_next_step.remove_dependency();
        }
        return;
    }

    // Their order changes the result
    quick_sort(&mut ids, |a, b| a < b);
    let one_thread = world.max_concurrency == 1;
    let update = |id: &BodyID| {
        let body = world.bodies().get(id.get_index());
        SoftBodyUpdate::new(body, world.options.gravity, world.step_delta_time, one_thread)
    };
    assert!(step.soft_bodies.set(ids.iter().map(update).collect()).is_ok());

    // Each job waits for all jobs of the kind before it, so the last kind comes first
    let num_jobs = world.max_concurrency;
    let job = world.job(step, "SoftBodyFinalize", |world, step, _| {
        finalize(world, step);
        if !step.is_last {
            step.jobs.start_next_step.remove_dependency();
        }
    });
    jobs.soft_body_finalize.set(scope.create_jobs("SoftBodyFinalize", 1, num_jobs, job));
    let simulate = |i| {
        let job = world.job(step, "SoftBodySimulate", move |world, step, scope| {
            simulate(world, step, i, scope);
            step.jobs.soft_body_finalize.remove_dependency();
        });
        scope.create_job("SoftBodySimulate", num_jobs, job)
    };
    jobs.soft_body_simulate.set((0..num_jobs).map(simulate).collect::<Vec<_>>());
    let job = world.job(step, "SoftBodyCollide", |world, step, _| {
        collide(world, step);
        step.jobs.soft_body_simulate.remove_dependency();
    });
    scope.create_jobs("SoftBodyCollide", num_jobs as usize, 0, job);
}

/// Finds what each soft body can hit. C++: `JobSoftBodyCollide`.
fn collide(world: &StepWorld, step: &Step) {
    let (bodies, shared, updates) = (world.bodies(), &world.shared, step.soft_bodies());
    while let Some(batch) = step.next_soft_body.take(1, updates.len() as u32) {
        let update = &updates[batch.start as usize];
        let soft_body = bodies.get(update.body_id.get_index());
        let layer = soft_body.get_object_layer();
        let search = CollisionSearch {
            context: Some(world.context()),
            center_of_mass_transform: update.center_of_mass_transform,
            broad_phase: &*shared.broad_phase,
            broad_phase_layer_filter: &DefaultBroadPhaseLayerFilter {
                object_vs_broad_phase_layer_filter: &*shared.object_vs_broad_phase_layer_filter,
                layer,
            },
            object_layer_filter: &DefaultObjectLayerFilter {
                object_layer_pair_filter: &*shared.object_layer_pair_filter,
                layer,
            },
            sim_shape_filter: world.options.sim_shape_filter.as_deref(),
            combine_friction: world.callbacks.combine_friction,
            combine_restitution: world.callbacks.combine_restitution,
            listener: world.options.soft_body_contact_listener.as_deref(),
        };
        update.determine_colliding_shapes(&search, &mut |other, f| {
            if let Some(other) = bodies.try_get(other) {
                f(soft_body, other);
            }
        });
    }
}

/// Works on all soft bodies until they are done. Several jobs can work on one of them. C++: `JobSoftBodySimulate`.
fn simulate(world: &StepWorld, step: &Step, job: u32, scope: &JobScope) {
    let (options, updates) = (&world.options, step.soft_bodies());
    let listener = options.soft_body_contact_listener.as_deref();
    // Each job starts at another body
    let start = job as usize * updates.len() / world.max_concurrency as usize;
    loop {
        let (mut did_work, mut is_done) = (false, true);
        for update in updates[start..].iter().chain(&updates[..start]) {
            let body = world.bodies().get_step(update.body_id.get_index());
            // Stays with one body as long as possible, because its data is in the cache
            let status = loop {
                match update.parallel_update(body, Some(world.context()), listener, &options.settings) {
                    EStatus::DidWork => did_work = true,
                    status => break status,
                }
            };
            is_done &= status == EStatus::Done;
        }
        // After a panic in a job a body can be never done
        if is_done || scope.is_cancelled() {
            return;
        }
        if !did_work {
            thread::yield_now();
        }
    }
}

/// Moves the soft bodies and changes the velocities of what they hit, in a fixed order. C++: `JobSoftBodyFinalize`.
fn finalize(world: &StepWorld, step: &Step) {
    let context = world.step_listener_context(step);
    let notify = |ids: &mut Vec<BodyID>| {
        world.shared.broad_phase.notify_bodies_aabb_changed(ids, false);
        ids.clear();
    };
    let deactivate = |ids: &mut Vec<BodyID>| {
        world.active_bodies().deactivate(world.bodies().arrays(), ids);
        ids.clear();
    };
    // The batches are those of C++, because a listener sees when bodies fall asleep
    let (mut moved, mut can_sleep) = (Vec::with_capacity(BODIES_BATCH), Vec::with_capacity(BODIES_BATCH));
    for update in step.soft_bodies() {
        for &(body, linear, angular) in update.get_velocity_changes() {
            context.body_interface().add_linear_and_angular_velocity(body, linear, angular);
        }
        world.bodies().get_step(update.body_id.get_index()).move_soft_body(update.get_delta_position());
        moved.push(update.body_id);
        if moved.len() == BODIES_BATCH {
            notify(&mut moved);
        }
        if update.get_can_sleep() == ECanSleep::CanSleep {
            can_sleep.push(update.body_id);
            if can_sleep.len() == BODIES_BATCH {
                deactivate(&mut can_sleep);
            }
        }
    }
    if !moved.is_empty() {
        notify(&mut moved);
    }
    deactivate(&mut can_sleep);
}
