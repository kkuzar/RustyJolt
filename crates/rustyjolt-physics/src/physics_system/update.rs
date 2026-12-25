// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `PhysicsSystem::update`: the locks, the graph of the jobs, and what happens after a panic.

use super::step_world::{MAX_CONCURRENCY, Step, StepJobs, StepWorld};
use super::{
    SystemShared, body_pair_queue::BodyPairQueues, ccd, find_collisions, gravity, integrate, soft_body, solve,
};
use crate::*;
use rustyjolt_core::sync::{AtomicU32, MutexGuard, Ordering::Relaxed, lock};
use rustyjolt_core::{Barrier, JobHandle, JobScope, JobSystem};
use rustyjolt_math::std_min;
use std::panic::{AssertUnwindSafe, catch_unwind, resume_unwind};
use std::sync::Arc;

/// The number of constraints that a job takes at once.
const DETERMINE_ACTIVE_CONSTRAINTS_BATCH_SIZE: u32 = 64;

/// The number of batches of the splitter: the contacts and constraints in one of them.
const SPLIT_BATCH_SIZE: u32 = 32;

impl PhysicsSystem {
    /// Simulates `delta_time` seconds in `collision_steps` equal steps. The world stays valid after an error.
    ///
    /// A panic in a callback stops the step and comes back to the caller. Then some bodies have moved and others not, and
    /// the contacts are forgotten, but the next update works.
    ///
    /// The step listeners of two systems that update at the same time must not use each other's system: both would wait.
    #[must_use]
    pub fn update(&self, delta_time: f32, collision_steps: u32, jobs: &Arc<dyn JobSystem>) -> EPhysicsUpdateError {
        profile!("PhysicsSystem::Update");
        debug_assert!(collision_steps > 0 && delta_time >= 0.0);
        let shared = &self.shared;
        // What the user replaces during the step is dropped here, after all locks: its `drop` can use this system
        let (callbacks, options, _activation_listener);
        // Code of the user, so before the lock
        let max_concurrency = jobs.max_concurrency().clamp(1, MAX_CONCURRENCY as usize) as u32;
        let _update = self.lock_update("PhysicsSystem::update");
        callbacks = shared.contacts.get_callbacks();
        _activation_listener = self.get_body_activation_listener();
        // Cleans up while nothing else is locked
        shared.broad_phase.frame_sync();
        // Only now, because a collector of a query can wait for this lock
        let step_listeners = lock(&shared.step_listeners);

        let active_bodies = shared.bodies.active_bodies();
        let is_active = !active_bodies.is_empty(EBodyType::RigidBody) || !active_bodies.is_empty(EBodyType::SoftBody);
        if !is_active && step_listeners.is_empty() || delta_time <= 0.0 {
            shared.update_without_step(delta_time > 0.0, &callbacks);
            return EPhysicsUpdateError::NONE;
        }

        // The impulses of the last step are the first guess for this one. They depend on the time. After a hit they are too
        // large, so the ratio has a limit: the solver could not correct more.
        let num_steps = collision_steps.max(1);
        let step_delta_time = delta_time / num_steps as f32;
        let previous;
        (previous, options) = self.change_options(|options| {
            (std::mem::replace(&mut options.previous_step_delta_time, step_delta_time), options.clone())
        });
        let warm_start_impulse_ratio = if previous > 0.0 { std_min(step_delta_time / previous, 4.0) } else { 0.0 };

        let max_pairs = options.settings.max_in_flight_body_pairs.max(0) as u32;
        let steps =
            (0..num_steps).map(|i| Step::new(i, num_steps, BodyPairQueues::new(max_concurrency, max_pairs))).collect();

        let mut locks = StepLocks::new(shared);
        let world = Arc::new(StepWorld {
            shared: shared.clone(),
            options: options.clone(),
            callbacks: callbacks.clone(),
            cold: locks.bodies.take_cold(),
            constraints: std::mem::take(&mut *locks.constraints),
            step_listeners: step_listeners.clone(),
            step_delta_time,
            warm_start_impulse_ratio,
            max_concurrency,
            errors: AtomicU32::new(0),
            steps,
        });
        locks.world = Some(world.clone());

        let barrier = Barrier::new(jobs);
        build_jobs(&world, &barrier);
        if let Err(panic) = barrier.wait() {
            drop(world);
            resume_unwind(panic.payload); // `locks` cleans up
        }

        let last = &world.steps[world.steps.len() - 1];
        world.validate_bounds();
        shared.contacts.recycle(last.take_contacts());
        locks.is_done = true;
        EPhysicsUpdateError(world.errors.load(Relaxed))
    }
}

impl SystemShared {
    /// For an update in which nothing moves.
    fn update_without_step(&self, time_passes: bool, callbacks: &ContactCallbacks) {
        let bodies = self.bodies.lock_all_bodies();
        let _modifications = self.broad_phase.lock_modifications();
        self.broad_phase.update_finalize(self.update_prepare());
        if time_passes {
            // The contacts of the last step are gone
            let _step_scope = self.bodies.lock_context().enter_step();
            let context = StepContext::new(bodies.bodies(), &*self.broad_phase, &self.contacts);
            let finalize = || self.contacts.finalize_cache_and_call_contact_removed(context, callbacks, 0, 0);
            if let Err(panic) = catch_unwind(AssertUnwindSafe(finalize)) {
                self.contacts.clear();
                resume_unwind(panic);
            }
        }
    }

    fn update_prepare(&self) -> UpdateState {
        self.broad_phase.update_prepare().expect("the broad phase has nodes for all bodies")
    }
}

/// What an update locks. `drop` puts bodies and constraints back, and cleans up when the update did not finish.
struct StepLocks<'a> {
    shared: &'a SystemShared,
    world: Option<Arc<StepWorld>>,
    is_done: bool,
    constraints: MutexGuard<'a, ConstraintList>,
    _modifications: MutexGuard<'a, ()>,
    bodies: BodiesLock<'a>,
}

impl<'a> StepLocks<'a> {
    fn new(shared: &'a SystemShared) -> Self {
        let bodies = shared.bodies.lock_all_bodies();
        let modifications = shared.broad_phase.lock_modifications();
        let constraints = shared.constraints.lock_all();
        Self { shared, world: None, is_done: false, constraints, _modifications: modifications, bodies }
    }

    /// Makes the world valid after a panic in a job.
    fn clean_up(&mut self, steps: &[Step]) {
        let shared = self.shared;
        for state in steps.iter().filter_map(|step| lock(&step.broad_phase_update).take()) {
            shared.broad_phase.update_finalize(state);
        }
        shared.contacts.clear();
        shared.islands.reset();
        // Some bodies have moved without an update of the bounding box
        let bodies = self.bodies.bodies();
        let mut ids = shared.bodies_in_broad_phase(bodies);
        ids.iter().for_each(|id| bodies.get_step(id.get_index()).calculate_world_space_bounds_internal());
        shared.broad_phase.notify_bodies_aabb_changed(&mut ids, false);
        // A constraint of the user can panic again. The others are still reset.
        for i in 0..self.constraints.len() {
            let _ = catch_unwind(AssertUnwindSafe(|| self.constraints.lock(i).reset_warm_start()));
        }
    }
}

impl Drop for StepLocks<'_> {
    fn drop(&mut self) {
        // The barrier has dropped all jobs, so this is the last one
        if let Some(world) = self.world.take().and_then(Arc::into_inner) {
            self.bodies.put_cold(world.cold);
            *self.constraints = world.constraints;
            if !self.is_done {
                world.steps.iter().for_each(|step| step.put_constraints(&self.constraints));
                self.clean_up(&world.steps);
            }
        }
    }
}

impl StepWorld {
    /// For assertions, between two steps.
    fn validate_bounds(&self) {
        // See `solve_position_constraints`: then those of large islands are old
        let settings = &self.options.settings;
        if settings.num_position_steps > 0 || !settings.use_large_island_splitter {
            self.shared.bodies.validate_active_body_bounds(self.bodies());
        }
    }
}

/// The number of jobs for `num_items`, at least 1.
fn num_jobs(num_items: u32, batch_size: u32, max_jobs: u32) -> u32 {
    num_items.div_ceil(batch_size).min(max_jobs).max(1)
}

/// Makes the jobs of all steps, in the order of C++. The first can start before the last exists, so a job must have one
/// dependency more until all the jobs that it starts exist.
fn build_jobs(world: &Arc<StepWorld>, scope: &JobScope) {
    profile!("Build Jobs");
    let active_bodies = world.active_bodies();
    let (settings, max_concurrency) = (&world.options.settings, world.max_concurrency);
    let num_active_bodies = active_bodies.len(EBodyType::RigidBody);
    let num_constraints = world.constraints.len();
    let num_step_listener_jobs = match world.step_listeners.len() as u32 {
        0 => 0,
        n => {
            let listeners_per_job = step_listeners_batch_size(settings)
                .saturating_mul(settings.step_listener_batches_per_job.max(1) as u32);
            (n / listeners_per_job).min(max_concurrency).max(1)
        }
    };
    // The first two leave a thread for the preparation of the broad phase and one for each other
    let num_apply_gravity_jobs = num_jobs(num_active_bodies, gravity::BATCH_SIZE, max_concurrency.saturating_sub(2));
    let num_determine_active_constraints_jobs =
        num_jobs(num_constraints, DETERMINE_ACTIVE_CONSTRAINTS_BATCH_SIZE, max_concurrency.saturating_sub(2));
    let num_setup_velocity_constraints_jobs = num_jobs(num_constraints, solve::SETUP_BATCH_SIZE, max_concurrency);
    // All jobs wait for the islands of the constraints: else a contact with a wheel can activate a body before they are built,
    // its sleep timer is not reset, and the result depends on the threads. C++ lets only the first job wait
    // (PhysicsSystem.cpp:325, 381); its result with one thread is ours with any number.
    let num_find_collisions_jobs =
        num_jobs(num_active_bodies, find_collisions::ACTIVE_BODIES_BATCH_SIZE, max_concurrency)
            .max(max_concurrency.min(2));
    let num_integrate_velocity_jobs = num_jobs(num_active_bodies, integrate::BATCH_SIZE, max_concurrency);

    world.steps[0].set_num_active_bodies_at_step_start(active_bodies);

    for step in &world.steps {
        let jobs = &step.jobs;
        let create = Create { world, step, scope };
        // The first step starts at once
        let num_previous_step = u32::from(!step.is_first);
        let num_step_listeners_or_previous_step =
            if num_step_listener_jobs > 0 { num_step_listener_jobs } else { num_previous_step };

        // This job ends before the bodies move, are added or removed.
        // It waits for: find collisions, broad phase prepare, end of build
        jobs.update_broad_phase_finalize.set(create.jobs(
            "UpdateBroadPhaseFinalize",
            1,
            num_find_collisions_jobs + 2,
            |world, step, _| {
                debug_assert_eq!(step.active_find_collision_jobs.count(), 0);
                let state = lock(&step.broad_phase_update).take();
                world.shared.broad_phase.update_finalize(state.expect("the update is prepared"));
                step.jobs.pre_integrate_velocity.remove_dependency();
            },
        ));

        jobs.broad_phase_prepare.set(create.jobs("UpdateBroadPhasePrepare", 1, num_previous_step, |world, step, _| {
            *lock(&step.broad_phase_update) = Some(world.shared.update_prepare());
            step.jobs.update_broad_phase_finalize.remove_dependency();
        }));

        // Waits for: apply gravity, determine active constraints, end of build, build islands
        step.active_find_collision_jobs.set_first(num_find_collisions_jobs);
        let find_collisions = |i| {
            let num_dependencies = num_apply_gravity_jobs + num_determine_active_constraints_jobs + 2;
            let job = world.job(step, "FindCollisions", move |world, step, scope| {
                find_collisions::find_collisions(world, step, i, scope)
            });
            scope.create_job("FindCollisions", num_dependencies, job)
        };
        jobs.find_collisions.set((0..num_find_collisions_jobs).map(find_collisions).collect::<Vec<_>>());

        // Waits for: step listeners or previous step
        jobs.apply_gravity.set(create.jobs(
            "ApplyGravity",
            num_apply_gravity_jobs,
            num_step_listeners_or_previous_step,
            |world, step, _| {
                gravity::apply_gravity(world, step);
                step.jobs.find_collisions.remove_dependency();
            },
        ));

        // Waits for: determine active constraints, end of build
        jobs.setup_velocity_constraints.set(create.jobs(
            "SetupVelocityConstraints",
            num_setup_velocity_constraints_jobs,
            num_determine_active_constraints_jobs + 1,
            |world, step, _| {
                solve::setup_velocity_constraints(world, step);
                step.jobs.solve_velocity_constraints.remove_dependency();
            },
        ));

        // Waits for: determine active constraints, end of build
        jobs.build_islands_from_constraints.set(create.jobs(
            "BuildIslandsFromConstraints",
            1,
            num_determine_active_constraints_jobs + 1,
            |world, step, _| {
                build_islands_from_constraints(world, step);
                step.jobs.find_collisions.remove_dependency(); // Now all bodies are active
                step.jobs.finalize_islands.remove_dependency();
            },
        ));

        // Waits for: step listeners or previous step
        jobs.determine_active_constraints.set(create.jobs(
            "DetermineActiveConstraints",
            num_determine_active_constraints_jobs,
            num_step_listeners_or_previous_step,
            |world, step, _| {
                determine_active_constraints(world, step);
                step.jobs.build_islands_from_constraints.remove_dependency();
                // The last, because they can use all threads. The setup is more urgent.
                step.jobs.setup_velocity_constraints.remove_dependency();
                step.jobs.find_collisions.remove_dependency();
            },
        ));

        jobs.step_listeners.set(create.jobs(
            "StepListeners",
            num_step_listener_jobs,
            num_previous_step,
            |world, step, _| {
                step_listeners(world, step);
                step.jobs.start_after_step_listeners();
            },
        ));

        // Now the previous step can start this one
        if !step.is_first {
            world.steps[step.index as usize - 1].jobs.start_next_step.remove_dependency();
        }

        // Waits for: find collisions, build islands from constraints, end of build
        jobs.finalize_islands.set(create.jobs("FinalizeIslands", 1, num_find_collisions_jobs + 2, |world, step, _| {
            debug_assert_eq!(step.active_find_collision_jobs.count(), 0);
            finalize_islands(world, step);
            step.jobs.solve_velocity_constraints.remove_dependency();
            step.jobs.body_set_island_index.remove_dependency();
        }));

        // Find collisions could start too, but then it could take the thread for the setup of the constraints
        jobs.build_islands_from_constraints.remove_dependency();

        // Waits for: find continuous collisions
        jobs.contact_removed_callbacks.set(create.jobs("ContactRemovedCallbacks", 1, 1, |world, step, _| {
            contact_removed_callbacks(world, step);
            if !step.is_last {
                step.jobs.start_next_step.remove_dependency();
            }
        }));

        // Waits for: finalize islands, end of build
        jobs.body_set_island_index.set(create.jobs("BodySetIslandIndex", 1, 2, |world, step, _| {
            body_set_island_index(world, step);
            step.jobs.solve_position_constraints.remove_dependency();
        }));

        // Waits for: soft bodies, contact removed callbacks, build of the next step
        if !step.is_last {
            jobs.start_next_step.set(create.jobs("StartNextStep", 1, 3, |world, step, _| start_next_step(world, step)));
        }

        // Waits for: finalize islands, setup velocity constraints, end of build
        jobs.solve_velocity_constraints.set(create.jobs(
            "SolveVelocityConstraints",
            max_concurrency,
            num_setup_velocity_constraints_jobs + 2,
            |world, step, scope| {
                solve::solve_velocity_constraints(world, step, scope);
                step.jobs.pre_integrate_velocity.remove_dependency();
            },
        ));

        jobs.setup_velocity_constraints.remove_dependency(); // The first, see above
        jobs.find_collisions.remove_dependency();
        jobs.finalize_islands.remove_dependency();

        // Waits for: broad phase finalize, solve velocity constraints, end of build
        jobs.pre_integrate_velocity.set(create.jobs(
            "PreIntegrateVelocity",
            1,
            2 + max_concurrency,
            |world, step, _| {
                integrate::pre_integrate_velocity(world, step);
                step.jobs.integrate_velocity.remove_dependency();
            },
        ));

        jobs.update_broad_phase_finalize.remove_dependency();
        jobs.solve_velocity_constraints.remove_dependency();

        // Waits for: pre integrate velocity, end of build
        jobs.integrate_velocity.set(create.jobs(
            "IntegrateVelocity",
            num_integrate_velocity_jobs,
            2,
            |world, step, _| {
                integrate::integrate_velocity(world, step);
                step.jobs.post_integrate_velocity.remove_dependency();
            },
        ));

        jobs.pre_integrate_velocity.remove_dependency();

        // Waits for: integrate velocity, end of build
        jobs.post_integrate_velocity.set(create.jobs(
            "PostIntegrateVelocity",
            1,
            num_integrate_velocity_jobs + 1,
            |world, step, scope| {
                ccd::post_integrate_velocity(world, step, scope);
                step.jobs.resolve_ccd_contacts.remove_dependency();
            },
        ));

        jobs.integrate_velocity.remove_dependency();

        // Waits for: post integrate velocity, find continuous collisions (which that job adds), end of build
        jobs.resolve_ccd_contacts.set(create.jobs("ResolveCCDContacts", 1, 2, |world, step, _| {
            ccd::resolve_ccd_contacts(world, step);
            step.jobs.solve_position_constraints.remove_dependency();
        }));

        jobs.post_integrate_velocity.remove_dependency();

        // Waits for: resolve continuous collisions, body set island index, end of build
        jobs.solve_position_constraints.set(create.jobs(
            "SolvePositionConstraints",
            max_concurrency,
            3,
            |world, step, scope| {
                solve::solve_position_constraints(world, step, scope);
                step.jobs.soft_body_prepare.remove_dependency();
            },
        ));

        jobs.resolve_ccd_contacts.remove_dependency();
        jobs.body_set_island_index.remove_dependency();

        // Waits for: solve position constraints
        jobs.soft_body_prepare.set(create.jobs("SoftBodyPrepare", 1, max_concurrency, soft_body::prepare));

        jobs.solve_position_constraints.remove_dependency();
    }
}

/// Makes jobs of a step.
struct Create<'a> {
    world: &'a Arc<StepWorld>,
    step: &'a Step,
    scope: &'a JobScope,
}

impl Create<'_> {
    fn jobs(
        &self,
        name: &'static str,
        num_jobs: u32,
        num_dependencies: u32,
        function: fn(&Arc<StepWorld>, &Step, &JobScope),
    ) -> Vec<JobHandle> {
        self.scope.create_jobs(name, num_jobs as usize, num_dependencies, self.world.job(self.step, name, function))
    }
}

impl StepJobs {
    fn start_after_step_listeners(&self) {
        self.apply_gravity.remove_dependency();
        self.determine_active_constraints.remove_dependency();
    }
}

/// The number of listeners that a job takes at once.
fn step_listeners_batch_size(settings: &PhysicsSettings) -> u32 {
    settings.step_listeners_batch_size.max(1) as u32
}

/// The job that calls the step listeners.
fn step_listeners(world: &StepWorld, step: &Step) {
    let context = world.step_listener_context(step);
    let (batch_size, end) = (step_listeners_batch_size(&world.options.settings), world.step_listeners.len() as u32);
    while let Some(batch) = step.step_listener_read.take(batch_size, end) {
        batch.for_each(|i| world.step_listeners[i as usize].on_step(&context));
    }
}

/// The job that finds the active constraints.
fn determine_active_constraints(world: &StepWorld, step: &Step) {
    let read = &step.determine_active_constraint_read;
    while let Some(batch) = read.take(DETERMINE_ACTIVE_CONSTRAINTS_BATCH_SIZE, world.constraints.len()) {
        // The step only uses these. A body that it activates can make more constraints active.
        let active = world.constraints.get_active_constraints(batch, world.bodies());
        lock(&step.found_active_constraints).extend(active);
    }
}

/// The job that links the bodies of constraints.
fn build_islands_from_constraints(world: &StepWorld, step: &Step) {
    let active = step.active_constraints();
    let links = world.constraints.build_islands(active, &world.shared.islands, world.bodies(), world.active_bodies());
    assert!(step.constraint_links.set(links).is_ok());
}

/// The job that makes the islands after all contacts were found. Now the list of active bodies does not change.
fn finalize_islands(world: &StepWorld, step: &Step) {
    let active_bodies = world.active_bodies();
    let num_active_bodies = active_bodies.len(EBodyType::RigidBody);
    let indices = (0..num_active_bodies).map(|i| active_bodies.get(EBodyType::RigidBody, i).get_index());
    let links = step.constraint_links.get().expect("the constraints are linked");
    let contacts = world.shared.contacts.take_contacts();
    let islands = world.shared.islands.finalize(indices, links, contacts.len());
    if world.options.settings.use_large_island_splitter {
        let splitter = LargeIslandSplitter::new(&islands, num_active_bodies, SPLIT_BATCH_SIZE);
        assert!(step.splitter.set(splitter).is_ok());
    }
    step.set_islands(islands, contacts);
}

/// The job that gives each body its island, for drawing.
fn body_set_island_index(world: &StepWorld, step: &Step) {
    let (bodies, islands) = (world.bodies(), step.islands());
    for island in 0..islands.len() {
        islands.bodies(island).iter().for_each(|&index| bodies.get_step(index).set_island_index_internal(island));
    }
}

/// The job that calls the contact listener for contacts that are gone.
fn contact_removed_callbacks(world: &StepWorld, step: &Step) {
    let shared = &world.shared;
    shared.bodies.validate_contact_cache_for_all_bodies();
    shared.contacts.finalize_cache_and_call_contact_removed(
        world.context(),
        &world.callbacks,
        step.num_body_pairs.load(Relaxed),
        step.num_manifolds.load(Relaxed),
    );
}

/// The job that starts the step after `step`.
fn start_next_step(world: &StepWorld, step: &Step) {
    world.validate_bounds();
    let next = &world.steps[step.index as usize + 1];
    next.set_num_active_bodies_at_step_start(world.active_bodies());
    world.shared.contacts.recycle(step.take_contacts());

    // In the order of the first step
    next.jobs.broad_phase_prepare.remove_dependency();
    if world.step_listeners.is_empty() {
        next.jobs.start_after_step_listeners();
    } else {
        next.jobs.step_listeners.remove_dependency();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::soft_body::{SoftBodyCreationSettings, SoftBodySharedSettings};
    use rustyjolt_core::sync::Mutex;
    use rustyjolt_core::{JobSystemSingleThreaded, JobSystemThreadPool};
    use rustyjolt_math::{Quat, RVec3, Real, Vec3};
    use std::sync::atomic::AtomicBool;
    use std::time::Duration;

    const JOBS: [&str; 23] = [
        "StepListeners",
        "UpdateBroadPhasePrepare",
        "UpdateBroadPhaseFinalize",
        "FindCollisions",
        "ApplyGravity",
        "SetupVelocityConstraints",
        "BuildIslandsFromConstraints",
        "DetermineActiveConstraints",
        "FinalizeIslands",
        "ContactRemovedCallbacks",
        "BodySetIslandIndex",
        "StartNextStep",
        "SolveVelocityConstraints",
        "PreIntegrateVelocity",
        "IntegrateVelocity",
        "PostIntegrateVelocity",
        "FindCCDContacts",
        "ResolveCCDContacts",
        "SolvePositionConstraints",
        "SoftBodyPrepare",
        "SoftBodyCollide",
        "SoftBodySimulate",
        "SoftBodyFinalize",
    ];

    struct NoListener;

    impl PhysicsStepListener for NoListener {
        fn on_step(&self, _: &StepListenerContext) {}
    }

    fn position(i: u32) -> RVec3 {
        RVec3::new(4.0 * i as Real, 0.0, 0.0)
    }

    /// 200 bodies that fall fast enough for a cast, and 3 soft bodies, which the result does not have. None touches
    /// another.
    fn falling_bodies() -> (PhysicsSystem, Vec<BodyID>) {
        let system = PhysicsSystem::new(PhysicsSystemSettings {
            max_bodies: 203,
            num_body_mutexes: 0,
            max_body_pairs: 100,
            max_contact_constraints: 100,
            broad_phase_layer_interface: Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1)),
            object_vs_broad_phase_layer_filter: Arc::new(()),
            object_layer_pair_filter: Arc::new(()),
        })
        .unwrap();
        system.add_step_listener(Arc::new(NoListener));
        let shape: Shape = SphereShape::new(0.5, None).unwrap().into();
        for i in 0..200 {
            let (rotation, motion) = (Quat::identity(), EMotionType::Dynamic);
            let mut body = BodyCreationSettings::new(shape.clone(), position(i), rotation, motion, ObjectLayer(0));
            body.allow_sleeping = false;
            body.motion_quality = EMotionQuality::LinearCast;
            body.linear_velocity = Vec3::new(0.0, -20.0, 0.0);
            system.get_body_interface().create_and_add_body(&body, EActivation::Activate).unwrap();
        }
        let bodies = system.get_bodies();
        let cube = Arc::new(SoftBodySharedSettings::create_cube(3, 0.5).unwrap());
        for i in 0..3 {
            let position = position(i) + Vec3::new(0.0, 0.0, 100.0);
            let mut body = SoftBodyCreationSettings::new(cube.clone(), position, Quat::identity(), ObjectLayer(0));
            body.allow_sleeping = false;
            system.get_body_interface().create_and_add_soft_body(&body, EActivation::Activate).unwrap();
        }
        (system, bodies)
    }

    fn check_panics(jobs: &Arc<dyn JobSystem>) {
        let (system, bodies) = falling_bodies();
        let interface = system.get_body_interface();
        let update = |delta_time| assert_eq!(system.update(delta_time, 1, jobs), EPhysicsUpdateError::NONE);
        for job in JOBS {
            // Bodies 0 and 1 touch
            for (i, &id) in (0..).zip(&bodies) {
                let position = if i == 1 { RVec3::new(0.95, 0.0, 0.0) } else { position(i) };
                interface.set_position(id, position, EActivation::Activate);
                interface.set_linear_velocity(id, Vec3::new(0.0, -20.0, 0.0));
            }
            update(0.001);
            assert!(system.were_bodies_in_contact(bodies[0], bodies[1]));

            system.change_options(|options| {
                options.before_job = Some(Arc::new(move |_, name| assert!(name != job, "a panic of the test")))
            });
            let panic = catch_unwind(AssertUnwindSafe(|| system.update(0.1, 3, jobs))).unwrap_err();
            assert_eq!(panic.downcast_ref(), Some(&"a panic of the test"), "{job}");
            system.change_options(|options| options.before_job = None);

            // The world is complete, and also the broad phase knows where the bodies are
            assert_eq!(system.get_num_active_bodies(EBodyType::RigidBody), 200);
            for &id in &bodies {
                let lock = system.get_body_lock_interface().read(id).unwrap();
                let bounds = lock.body().get_world_space_bounds();
                lock.body().validate_cached_bounds();
                assert!(system.get_bounds().contains_box(&bounds), "{job}");
            }
            // The contact is forgotten, and also its island
            assert!(!system.were_bodies_in_contact(bodies[0], bodies[1]), "{job}");
            interface.set_position(bodies[1], RVec3::new(0.0, 100.0, 0.0), EActivation::Activate);
            let velocity = interface.get_linear_velocity(bodies[0]);
            update(0.001);
            let [island0, island1] = [0, 1]
                .map(|i| system.get_body_lock_interface().read(bodies[i]).unwrap().body().get_island_index_internal());
            assert_ne!(island0, island1, "{job}");
            (0..100).for_each(|_| update(0.001));
            assert!(interface.get_linear_velocity(bodies[0]).get_y() < velocity.get_y(), "{job}");
        }
    }

    #[test]
    #[cfg_attr(panic = "abort", ignore = "catches a panic")]
    fn a_panic_in_a_job_ends_the_update() {
        check_panics(&(Arc::new(JobSystemSingleThreaded) as Arc<dyn JobSystem>));
        for threads in [0, 1, 7] {
            let pool = JobSystemThreadPool::new(Some(rustyjolt_testkit::workers(threads))).unwrap();
            check_panics(&pool.job_system());
        }
    }

    /// Delays one job after the other. No job that needs it may start before it.
    #[test]
    #[cfg_attr(target_family = "wasm", ignore = "needs threads")]
    fn jobs_wait_for_what_they_need() {
        const NEEDS: [(&str, &[&str]); 21] = [
            ("ApplyGravity", &["StepListeners"]),
            ("DetermineActiveConstraints", &["StepListeners"]),
            ("FindCollisions", &["ApplyGravity", "DetermineActiveConstraints"]),
            ("SetupVelocityConstraints", &["DetermineActiveConstraints"]),
            ("BuildIslandsFromConstraints", &["DetermineActiveConstraints"]),
            ("UpdateBroadPhaseFinalize", &["UpdateBroadPhasePrepare", "FindCollisions"]),
            ("FinalizeIslands", &["FindCollisions", "BuildIslandsFromConstraints"]),
            ("SolveVelocityConstraints", &["FinalizeIslands", "SetupVelocityConstraints"]),
            ("BodySetIslandIndex", &["FinalizeIslands"]),
            ("PreIntegrateVelocity", &["UpdateBroadPhaseFinalize", "SolveVelocityConstraints"]),
            ("IntegrateVelocity", &["PreIntegrateVelocity"]),
            ("PostIntegrateVelocity", &["IntegrateVelocity"]),
            ("FindCCDContacts", &["PostIntegrateVelocity"]),
            ("ResolveCCDContacts", &["PostIntegrateVelocity", "FindCCDContacts"]),
            ("ContactRemovedCallbacks", &["FindCCDContacts"]),
            ("SolvePositionConstraints", &["ResolveCCDContacts", "BodySetIslandIndex"]),
            ("SoftBodyPrepare", &["SolvePositionConstraints"]),
            ("SoftBodyCollide", &["SoftBodyPrepare"]),
            ("SoftBodySimulate", &["SoftBodyCollide"]),
            ("SoftBodyFinalize", &["SoftBodySimulate"]),
            ("StartNextStep", &["SoftBodyFinalize", "ContactRemovedCallbacks"]),
        ];
        let (system, _) = falling_bodies();
        let pool = JobSystemThreadPool::new(Some(7)).unwrap();
        let jobs = pool.job_system();
        let used_threads = Arc::new(AtomicBool::new(false));
        let caller = std::thread::current().id();
        for delayed in JOBS {
            let log = Arc::new(Mutex::new(Vec::new()));
            let (log2, was_delayed, used_threads) = (log.clone(), AtomicBool::new(false), used_threads.clone());
            let before_job = move |step, name| {
                if name == delayed && !was_delayed.swap(true, Relaxed) {
                    std::thread::sleep(Duration::from_millis(10));
                }
                used_threads.fetch_or(std::thread::current().id() != caller, Relaxed);
                lock(&log2).push((step, name));
            };
            system.change_options(|options| options.before_job = Some(Arc::new(before_job)));
            assert_eq!(system.update(0.05, 2, &jobs), EPhysicsUpdateError::NONE);

            let log = lock(&log);
            let first = |job| log.iter().position(|&l| l == job).unwrap();
            let last = |job| log.iter().rposition(|&l| l == job).unwrap();
            for step in 0..2 {
                for (job, needs) in NEEDS.iter().filter(|(job, _)| step == 0 || *job != "StartNextStep") {
                    for need in *needs {
                        assert!(last((step, need)) < first((step, job)), "{job} did not wait for {need}: {log:?}");
                    }
                }
                // All of these jobs wait for it, unlike in C++
                let build_islands = last((step, "BuildIslandsFromConstraints"));
                assert!(build_islands < first((step, "FindCollisions")), "{log:?}");
            }
            assert!(log[..first((0, "StartNextStep"))].iter().all(|&(step, _)| step == 0), "{log:?}");
        }
        assert!(used_threads.load(Relaxed), "the threads of the pool did nothing");
    }
}
