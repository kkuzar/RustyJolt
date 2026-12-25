// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::sleep::{BodiesToSleep, check_sleep_and_update_bounds};
use super::step_world::{BatchMemory, Step, StepWorld};
use crate::*;
use rustyjolt_core::JobScope;
use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed, lock, thread};

/// The number of constraints that a job takes at once. It is high, because few threads should do this.
pub const SETUP_BATCH_SIZE: u32 = 256;

/// The job that sets up the constraints.
pub fn setup_velocity_constraints(world: &StepWorld, step: &Step) {
    let active = step.active_constraints();
    while let Some(batch) = step.setup_velocity_constraints_read.take(SETUP_BATCH_SIZE, active.len() as u32) {
        let batch = &active[batch.start as usize..batch.end as usize];
        world.constraints.setup_velocity_constraints(batch, world.bodies(), world.step_delta_time);
    }
}

/// The job that solves the velocities of islands. It waits for batches, so it needs the scope to stop after a panic.
pub fn solve_velocity_constraints(world: &StepWorld, step: &Step, scope: &JobScope) {
    let islands = step.islands();
    let contacts = &*step.contacts();
    // Only the first step has another delta time than the step before it
    let warm_start_impulse_ratio = match world.options.settings.constraint_warm_start {
        true if step.is_first => world.warm_start_impulse_ratio,
        true => 1.0,
        false => 0.0,
    };
    let cache = &world.shared.contacts.impulse_cache();
    let velocity = Velocity { world, step, islands, contacts, cache, warm_start_impulse_ratio };
    let (mut solver, mut locked) = (ContactSolver::default(), Vec::new());
    let mut check_islands = true;
    let mut splitter = step.splitter.get();
    loop {
        // First the large islands
        if let Some(large) = splitter {
            match large.fetch_next_batch() {
                Fetch::Batch(batch) => {
                    velocity.solve_batch(large, batch);
                    continue;
                }
                Fetch::Waiting => {}
                Fetch::Done => splitter = None,
            }
        }

        if check_islands {
            let island = step.solve_velocity_next_island.0.fetch_add(1, Relaxed);
            // The islands after one without contacts and constraints have none either
            if island >= islands.len() || islands.contacts(island).is_empty() && islands.constraints(island).is_empty()
            {
                check_islands = false;
                continue;
            }

            // Give the simulation an order that does not depend on the threads
            contacts.indices_to_handles(islands.contacts(island));
            world.constraints.sort_constraints(step.active_constraints(), islands.constraints(island));
            contacts.sort(islands.contacts(island));

            match step.splitter.get() {
                Some(splitter) if splitter.is_large_island(island) => {
                    velocity.split_island(splitter, island);
                    if world.max_concurrency == 1 && islands.constraints(island).is_empty() {
                        velocity.solve_large_island(splitter, island, &mut solver);
                    }
                }
                _ => velocity.solve_island(island, &mut solver, &mut locked),
            }
        } else if splitter.is_none() || scope.is_cancelled() {
            return;
        } else {
            thread::yield_now();
        }
    }
}

/// The data of a job that solves velocities.
struct Velocity<'a> {
    world: &'a StepWorld,
    step: &'a Step,
    islands: &'a Islands,
    contacts: &'a Contacts,
    cache: &'a ImpulseCache<'a>,
    warm_start_impulse_ratio: f32,
}

impl<'a> Velocity<'a> {
    /// Makes the batches of a large island. In C++ this is the first part of `LargeIslandSplitter::SplitIsland`.
    fn split_island(&self, splitter: &LargeIslandSplitter, island: u32) {
        profile!("LargeIslandSplitter::SplitIsland");
        let (bodies, masks) = (self.world.bodies(), splitter.masks());
        let mut steps = CalculateSolverSteps::new(&self.world.options.settings);
        let contact = |handle: &AtomicU32| {
            let handle = handle.load(Relaxed);
            let contact = self.contacts.get(handle);
            let dynamic = [contact.body1, contact.body2].map(|id| {
                let body = bodies.get(id.get_index());
                body.is_dynamic().then(|| {
                    steps.add_body(body);
                    body.get_index_in_active_bodies_internal()
                })
            });
            if contact.flags & Contact::REPORT_SOLVED != 0 {
                steps.mark_on_contact_solved_callback();
            }
            (handle, masks.assign_split(dynamic[0], dynamic[1]))
        };
        let contacts: Vec<(u32, u32)> = self.islands.contacts(island).iter().map(contact).collect();
        let constraint = |index: &AtomicU32| {
            let index = index.load(Relaxed);
            let constraint = self.world.constraints.lock(index);
            steps.add_constraint(constraint.base());
            (index, constraint.build_island_splits(bodies, masks))
        };
        let constraints: Vec<(u32, u32)> = self.islands.constraints(island).iter().map(constraint).collect();
        steps.finalize();
        splitter.split_island(
            island,
            &contacts,
            &constraints,
            steps.get_num_velocity_steps(),
            steps.get_num_position_steps(),
            steps.get_num_on_contact_solved_callbacks(),
        );
    }

    /// One iteration of a batch. Iteration 0 is the warm start.
    fn solve_batch(&self, splitter: &LargeIslandSplitter, batch: SplitBatch) {
        let (world, contacts, bodies) = (self.world, self.contacts, self.world.bodies());
        {
            let memory = &mut *lock(&self.step.batches(splitter)[batch.batch as usize]);
            let BatchMemory { solver, constraints } = memory;
            let ratio = self.warm_start_impulse_ratio;
            if batch.iteration == 0 {
                world.constraints.take_batch(batch.constraints, constraints);
                constraints.iter_mut().for_each(|c| c.warm_start_velocity_constraint(bodies, ratio));
                solver.load_batch(contacts, batch.contacts);
                solver.warm_start_batch(contacts, bodies, ratio);
            } else {
                for constraint in constraints.iter_mut() {
                    constraint.solve_velocity_constraint(bodies, world.step_delta_time);
                }
                solver.solve_velocity_batch(contacts, bodies);
            }
            // C++ does it after the batch is marked. Here a callback never reads a batch that still works.
            if batch.is_last_iteration {
                self.cache.store_applied_impulses(contacts, solver);
                world.constraints.put_batch(constraints);
            }
        }
        let island = batch.island;
        if splitter.mark_batch_processed(batch) {
            self.report_contacts_solved(island, splitter.num_on_contact_solved_callbacks(island));
        }
    }

    /// Solves a large island without batches. That is faster, because the velocities stay in the memory of the solver.
    fn solve_large_island(&self, splitter: &LargeIslandSplitter, island: u32, solver: &mut ContactSolver) {
        let (contacts, bodies) = (self.contacts, self.world.bodies());
        let (handles, num_iterations) = splitter.take_all_contacts(island);
        solver.load(contacts, handles, bodies);
        solver.warm_start(contacts, bodies, self.warm_start_impulse_ratio, None);
        for _ in 1..num_iterations {
            solver.solve_velocity(contacts);
        }
        solver.store_velocities(bodies);
        self.cache.store_applied_impulses(contacts, solver);
        self.report_contacts_solved(island, splitter.num_on_contact_solved_callbacks(island));
    }

    /// Solves an island that is not split.
    fn solve_island(&self, island: u32, solver: &mut ContactSolver, locked: &mut Vec<ConstraintGuard<'a>>) {
        profile!("Island");
        let (world, contacts, bodies) = (self.world, self.contacts, self.world.bodies());
        let handles = self.islands.contacts(island);
        let ratio = self.warm_start_impulse_ratio;
        let mut steps = CalculateSolverSteps::new(&world.options.settings);
        world.constraints.lock_island(self.islands.constraints(island), locked);
        for constraint in locked.iter_mut() {
            steps.add_constraint(constraint.base());
            constraint.warm_start_velocity_constraint(bodies, ratio);
        }
        solver.load(contacts, handles, bodies);
        solver.warm_start(contacts, bodies, ratio, Some(&mut steps));
        steps.finalize();
        self.islands.set_num_position_steps(island, steps.get_num_position_steps());

        for _ in 0..steps.get_num_velocity_steps() {
            let mut applied_impulse = false;
            if !locked.is_empty() {
                profile!("ConstraintManager::sSolveVelocityConstraints");
                // The solver of the contacts has its own copy of the velocities
                solver.store_velocities(bodies);
                for constraint in locked.iter_mut() {
                    applied_impulse |= constraint.solve_velocity_constraint(bodies, world.step_delta_time);
                }
                solver.load_velocities(bodies);
            }
            if !handles.is_empty() {
                applied_impulse |= solver.solve_velocity(contacts);
            }
            if !applied_impulse {
                break;
            }
        }
        locked.clear();
        solver.store_velocities(bodies);
        self.cache.store_applied_impulses(contacts, solver);
        self.report_contacts_solved(island, steps.get_num_on_contact_solved_callbacks());
    }

    fn report_contacts_solved(&self, island: u32, num_to_report: u32) {
        if num_to_report > 0 {
            let (world, handles) = (self.world, self.islands.contacts(island));
            self.cache.report_contacts_solved(world.context(), &world.callbacks, self.contacts, handles, num_to_report);
        }
    }
}

/// The job that solves the positions of islands.
///
/// With 0 position steps a large island has no batch, so its bounding boxes stay old, its forces are not reset and it
/// never sleeps. C++ has the same bug.
pub fn solve_position_constraints(world: &StepWorld, step: &Step, scope: &JobScope) {
    let (bodies, islands, settings) = (world.bodies(), step.islands(), &world.options.settings);
    let contacts = &*step.contacts();
    let (delta_time, baumgarte) = (world.step_delta_time, settings.baumgarte);
    let (mut to_sleep, mut locked) = (BodiesToSleep::default(), Vec::new());
    let mut check_islands = true;
    let mut splitter = step.splitter.get();
    loop {
        // First the large islands
        if let Some(large) = splitter {
            match large.fetch_next_batch() {
                Fetch::Batch(batch) => {
                    if !batch.constraints.is_empty() {
                        profile!("ConstraintManager::sSolvePositionConstraints");
                        let constraints = &mut lock(&step.batches(large)[batch.batch as usize]).constraints;
                        if batch.iteration == 0 {
                            world.constraints.take_batch(batch.constraints, constraints);
                        }
                        for constraint in constraints.iter_mut() {
                            constraint.solve_position_constraint(bodies, delta_time, baumgarte);
                        }
                        if batch.is_last_iteration {
                            world.constraints.put_batch(constraints);
                        }
                    }
                    contacts.solve_position(batch.contacts, bodies, settings);
                    let island = batch.island;
                    if large.mark_batch_processed(batch) {
                        check_sleep_and_update_bounds(world, step, island, &mut to_sleep);
                    }
                    continue;
                }
                Fetch::Waiting => {}
                Fetch::Done => splitter = None,
            }
        }

        if check_islands {
            let island = step.solve_position_next_island.0.fetch_add(1, Relaxed);
            if island >= islands.len() {
                check_islands = false;
                continue;
            }
            if step.splitter.get().is_some_and(|splitter| splitter.is_large_island(island)) {
                continue;
            }
            profile!("Island");
            let (constraints, handles) = (islands.constraints(island), islands.contacts(island));
            if !constraints.is_empty() || !handles.is_empty() {
                world.constraints.lock_island(constraints, &mut locked);
                for _ in 0..islands.num_position_steps(island) {
                    let mut applied_impulse = false;
                    {
                        profile!("ConstraintManager::sSolvePositionConstraints");
                        for constraint in &mut locked {
                            applied_impulse |= constraint.solve_position_constraint(bodies, delta_time, baumgarte);
                        }
                    }
                    if !(contacts.solve_position(handles, bodies, settings) | applied_impulse) {
                        break;
                    }
                }
                locked.clear();
            }
            check_sleep_and_update_bounds(world, step, island, &mut to_sleep);
        } else if splitter.is_none() || scope.is_cancelled() {
            to_sleep.flush(world);
            return;
        } else {
            thread::yield_now();
        }
    }
}
