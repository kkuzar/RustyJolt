// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::process_body_pair::{Manifolds, process_body_pair};
use super::step_world::{Step, StepWorld};
use crate::*;
use rustyjolt_core::JobScope;
use rustyjolt_core::StaticArray;
use rustyjolt_core::sync::Ordering::{Acquire, Relaxed, Release};
use std::sync::Arc;

/// The number of active bodies that a job takes at once.
pub const ACTIVE_BODIES_BATCH_SIZE: u32 = 16;

/// The number of pairs in the queue of a job for which another job starts.
const NARROW_PHASE_BATCH_SIZE: u32 = 16;

/// The job that finds pairs of bodies and their contacts. `job` is its number, below `max_concurrency`.
pub fn find_collisions(world: &Arc<StepWorld>, step: &Step, job: u32, scope: &JobScope) {
    let mut contacts = world.shared.contacts.begin_job(Some(job));
    let mut pairs = FindPairs {
        world,
        step,
        job,
        writer: contacts.writer(world.contact_context()),
        manifolds: Manifolds::default(),
        early_out_fraction: CollisionCollectorTraitsCollideShape::INITIAL_EARLY_OUT_FRACTION,
    };
    // Without bodies the job starts with the pairs of the next job
    let mut read_queue = (job + 1) % step.body_pairs.num_queues();
    loop {
        if let Some(mut ids) = take_active_bodies(world, step) {
            let shared = &world.shared;
            shared.broad_phase.find_colliding_pairs(
                world.bodies(),
                &mut ids,
                world.options.settings.speculative_contact_distance,
                &*shared.object_vs_broad_phase_layer_filter,
                &*shared.object_layer_pair_filter,
                &mut pairs,
            );
            if step.body_pairs.len(job) >= NARROW_PHASE_BATCH_SIZE {
                try_spawn_job(world, step, scope);
            }
        } else if let Some(pair) = step.body_pairs.pop(&mut read_queue) {
            pairs.process(pair);
        } else {
            break;
        }
    }

    let counts = pairs.writer.finish();
    step.num_body_pairs.fetch_add(counts.num_body_pairs, Relaxed);
    step.num_manifolds.fetch_add(counts.num_manifolds, Relaxed);
    world.errors.fetch_or(counts.errors, Relaxed);
    // Before another job can get this number
    drop(contacts);

    step.active_find_collision_jobs.0.fetch_and(!(1 << job), Release);
    step.jobs.update_broad_phase_finalize.remove_dependency();
    step.jobs.finalize_islands.remove_dependency();
}

/// The next active bodies. Contacts can activate more of them during the search, so the index must stay below their number.
fn take_active_bodies(
    world: &StepWorld,
    step: &Step,
) -> Option<StaticArray<BodyID, { ACTIVE_BODIES_BATCH_SIZE as usize }>> {
    let (active_bodies, read) = (world.active_bodies(), &step.active_body_read.0);
    let mut begin = read.load(Relaxed);
    loop {
        let len = active_bodies.len(EBodyType::RigidBody);
        if begin >= len {
            return None;
        }
        let end = len.min(begin + ACTIVE_BODIES_BATCH_SIZE);
        match read.compare_exchange(begin, end, Relaxed, Relaxed) {
            Ok(_) => return Some((begin..end).map(|i| active_bodies.get(EBodyType::RigidBody, i)).collect()),
            Err(index) => begin = index,
        }
    }
}

/// Starts one more job when there is work for it.
fn try_spawn_job(world: &Arc<StepWorld>, step: &Step, scope: &JobScope) {
    let max_jobs = step.body_pairs.num_queues();
    let active_jobs = &step.active_find_collision_jobs.0;
    if active_jobs.load(Relaxed).count_ones() >= max_jobs {
        return;
    }
    let num_pairs: u32 = (0..max_jobs).map(|queue| step.body_pairs.len(queue)).sum();
    let read = step.active_body_read.0.load(Relaxed);
    let num_active_bodies = world.active_bodies().len(EBodyType::RigidBody) - read;
    let num_jobs = num_pairs.div_ceil(NARROW_PHASE_BATCH_SIZE) + num_active_bodies.div_ceil(ACTIVE_BODIES_BATCH_SIZE);
    loop {
        let job = active_jobs.load(Relaxed).trailing_ones();
        if job >= num_jobs.min(max_jobs) {
            return;
        }
        if active_jobs.fetch_or(1 << job, Acquire) & 1 << job == 0 {
            step.jobs.update_broad_phase_finalize.add_dependency(1);
            step.jobs.finalize_islands.add_dependency(1);
            let function =
                world.job(step, "FindCollisions", move |world, step, scope| find_collisions(world, step, job, scope));
            scope.create_job("FindCollisions", 0, function);
            return;
        }
    }
}

/// Puts the pairs of the broad phase into the queue of the job.
struct FindPairs<'a> {
    world: &'a StepWorld,
    step: &'a Step,
    job: u32,
    writer: ContactWriter<'a>,
    manifolds: Manifolds,
    early_out_fraction: f32,
}

impl FindPairs<'_> {
    fn process(&mut self, pair: BodyPair) {
        process_body_pair(self.world, &mut self.writer, &mut self.manifolds, pair);
    }
}

impl CollisionCollector<BodyPair, CollisionCollectorTraitsCollideShape> for FindPairs<'_> {
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, _: Option<&TransformedShape>) {
        {}
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    fn add_hit(&mut self, &pair: &BodyPair) {
        if !self.step.body_pairs.push(self.job, pair) {
            self.process(pair);
        }
    }
}
