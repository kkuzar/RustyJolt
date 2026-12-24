// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the jobs of an update share. C++ calls it `PhysicsUpdateContext`.

use super::{Options, SystemShared};
use crate::soft_body::SoftBodyUpdate;
use crate::*;
use rustyjolt_core::sync::{AtomicU32, Mutex, Ordering::Relaxed, RwLock, RwLockReadGuard, lock};
use rustyjolt_core::{JobHandle, JobScope};
use rustyjolt_math::{RVec3, Vec3};
use std::ops::Range;
use std::sync::{Arc, OnceLock, PoisonError};

/// The maximum number of jobs of one kind. C++ calls it `cMaxConcurrency`.
pub const MAX_CONCURRENCY: u32 = 32;

/// All jobs have it in an `Arc`. The bodies and constraints are moved into it and back after the last job.
pub struct StepWorld {
    pub shared: Arc<SystemShared>,
    pub options: Options,
    pub callbacks: ContactCallbacks,
    pub cold: ColdShards,
    pub constraints: ConstraintList,
    pub step_listeners: Vec<Arc<dyn PhysicsStepListener>>,
    /// The time of a collision step.
    pub step_delta_time: f32,
    pub warm_start_impulse_ratio: f32,
    /// At most [`MAX_CONCURRENCY`].
    pub max_concurrency: u32,
    /// The bits of `EPhysicsUpdateError`.
    pub errors: AtomicU32,
    pub steps: Box<[Step]>,
}

impl StepWorld {
    /// The function of a job of `step`, for [`JobScope::create_job`] with the same name. In it a function that locks a part
    /// of this system panics.
    pub fn job<F>(
        self: &Arc<Self>,
        step: &Step,
        _name: &'static str,
        function: F,
    ) -> impl FnOnce(&JobScope) + Clone + Send + use<F>
    where
        F: FnOnce(&Arc<Self>, &Step, &JobScope) + Clone + Send + 'static,
    {
        let (world, index) = (self.clone(), step.index as usize);
        move |scope: &JobScope| {
            let context = world.shared.bodies.lock_context();
            let _step_scope = (context.enter_step(), context.enter_job());
            #[cfg(test)]
            world.options.before_job.iter().for_each(|before_job| before_job(index as u32, _name));
            function(&world, &world.steps[index], scope);
        }
    }

    pub fn bodies(&self) -> Bodies<'_> {
        Bodies::new(self.shared.bodies.arrays(), &self.cold)
    }

    pub fn active_bodies(&self) -> &ActiveBodies {
        self.shared.bodies.active_bodies()
    }

    pub fn context(&self) -> StepContext<'_> {
        StepContext::new(self.bodies(), &*self.shared.broad_phase, &self.shared.contacts)
    }

    pub fn step_listener_context(&self, step: &Step) -> StepListenerContext<'_> {
        StepListenerContext::new(
            self.context(),
            (self.step_delta_time, self.options.gravity),
            (step.is_first, step.is_last),
            BodyInterface::in_step(&self.shared.bodies, &*self.shared.broad_phase, self.bodies()),
            &self.constraints,
            (&*self.shared.object_vs_broad_phase_layer_filter, &*self.shared.object_layer_pair_filter),
        )
    }

    pub fn contact_context(&self) -> ContactContext<'_> {
        ContactContext {
            step: self.context(),
            callbacks: &self.callbacks,
            settings: &self.options.settings,
            gravity: self.options.gravity,
            delta_time: self.step_delta_time,
            active_bodies: self.active_bodies(),
            islands: &self.shared.islands,
        }
    }
}

const fn assert_send_sync<T: Send + Sync>() {}
const _: () = assert_send_sync::<StepWorld>();

/// An atomic with a cache line of its own.
#[derive(Default)]
#[repr(align(128))]
pub struct Padded(pub AtomicU32);

impl Padded {
    /// Takes the next items of `0..end` for a job.
    pub fn take(&self, batch_size: u32, end: u32) -> Option<Range<u32>> {
        let begin = self.0.fetch_add(batch_size, Relaxed);
        (begin < end).then(|| begin..end.min(begin.saturating_add(batch_size)))
    }
}

/// The memory of a batch of a large island.
#[derive(Default)]
pub struct BatchMemory {
    pub solver: ContactSolver,
    pub constraints: BatchConstraints,
}

/// One collision step.
#[derive(Default)]
pub struct Step {
    /// The place in [`StepWorld::steps`].
    pub index: u32,
    pub is_first: bool,
    pub is_last: bool,
    pub broad_phase_update: Mutex<Option<UpdateState>>,
    num_active_bodies_at_step_start: AtomicU32,

    // The next item for the jobs of each kind
    pub step_listener_read: Padded,
    pub determine_active_constraint_read: Padded,
    pub setup_velocity_constraints_read: Padded,
    pub apply_gravity_read: Padded,
    pub active_body_read: Padded,
    pub integrate_velocity_read: Padded,
    pub solve_velocity_next_island: Padded,
    pub solve_position_next_island: Padded,
    pub next_ccd_body: Padded,
    pub next_soft_body: Padded,

    /// Places in [`StepWorld::constraints`], from the jobs that find them. [`Self::active_constraints`] takes them.
    pub found_active_constraints: Mutex<Vec<u32>>,
    active_constraints: OnceLock<Vec<u32>>,
    /// For [`IslandBuilder::finalize`].
    pub constraint_links: OnceLock<Vec<u32>>,

    pub body_pairs: super::body_pair_queue::BodyPairQueues,
    /// A bit for each [`JobFindCollisions`](super::find_collisions) that runs.
    pub active_find_collision_jobs: super::body_pair_queue::JobNumbers,
    pub num_body_pairs: AtomicU32,
    pub num_manifolds: AtomicU32,

    /// Set by the job that finalizes the islands. The next step gives the memory back to the manager.
    contacts: RwLock<Contacts>,
    islands: OnceLock<Islands>,
    /// Not set when the settings do not want it.
    pub splitter: OnceLock<LargeIslandSplitter>,
    /// By batch of the splitter: the memory of the batch between two iterations.
    batches: OnceLock<Box<[Mutex<BatchMemory>]>>,

    /// The bodies for continuous collision detection, found by the jobs that integrate. Their order depends on the threads.
    pub ccd_bodies: RwLock<Vec<CCDBody>>,
    /// The bodies with a hit and their places in [`Self::ccd_bodies`], from the jobs that cast.
    pub ccd_hits: Mutex<Vec<(u32, CCDBody)>>,
    /// By place in the list of active bodies: the place in [`Self::ccd_bodies`], or [`Self::NO_CCD_BODY`]. Not set when no
    /// active body has [`EMotionQuality::LinearCast`].
    pub active_body_to_ccd_body: OnceLock<Box<[AtomicU32]>>,

    /// The soft bodies, in the order of their IDs. The job that prepares them sets it.
    pub soft_bodies: OnceLock<Vec<SoftBodyUpdate>>,

    pub jobs: StepJobs,
}

impl Step {
    /// The body is not cast.
    pub const NO_CCD_BODY: u32 = u32::MAX;

    pub fn new(index: u32, num_steps: u32, body_pairs: super::body_pair_queue::BodyPairQueues) -> Self {
        Self { index, is_first: index == 0, is_last: index + 1 == num_steps, body_pairs, ..Self::default() }
    }

    /// Only these bodies get gravity: the first of the list of active bodies.
    pub fn num_active_bodies_at_step_start(&self) -> u32 {
        self.num_active_bodies_at_step_start.load(Relaxed)
    }

    /// Call it before the first job of the step.
    pub fn set_num_active_bodies_at_step_start(&self, active_bodies: &ActiveBodies) {
        self.num_active_bodies_at_step_start.store(active_bodies.len(EBodyType::RigidBody), Relaxed);
    }

    /// The constraints to solve: those that were active at the start of the step. Their order depends on the threads. Call
    /// it after all jobs that find them.
    pub fn active_constraints(&self) -> &[u32] {
        self.active_constraints.get_or_init(|| std::mem::take(&mut lock(&self.found_active_constraints)))
    }

    /// Call it once, after all contacts were found.
    pub fn set_islands(&self, islands: Islands, contacts: Contacts) {
        *self.contacts.write().unwrap_or_else(PoisonError::into_inner) = contacts;
        assert!(self.islands.set(islands).is_ok());
    }

    pub fn islands(&self) -> &Islands {
        self.islands.get().expect("the islands are made before the jobs that use them")
    }

    pub fn soft_bodies(&self) -> &[SoftBodyUpdate] {
        self.soft_bodies.get().expect("the soft bodies are prepared before the jobs that use them")
    }

    pub fn contacts(&self) -> RwLockReadGuard<'_, Contacts> {
        self.contacts.read().unwrap_or_else(PoisonError::into_inner)
    }

    /// Takes the memory for the next step.
    pub fn take_contacts(&self) -> Contacts {
        std::mem::take(&mut self.contacts.write().unwrap_or_else(PoisonError::into_inner))
    }

    pub fn batches(&self, splitter: &LargeIslandSplitter) -> &[Mutex<BatchMemory>] {
        self.batches.get_or_init(|| (0..splitter.max_batches()).map(|_| Mutex::default()).collect())
    }

    /// Gives the constraints back that the batches still have after a panic.
    pub fn put_constraints(&self, constraints: &ConstraintList) {
        self.batches.get().into_iter().flatten().for_each(|batch| constraints.put_batch(&mut lock(batch).constraints));
    }
}

/// A body that is cast through the world, and its first hit.
#[derive(Clone, Copy, Debug)]
pub struct CCDBody {
    /// How far the body wants to move.
    pub delta_position: Vec3,
    pub body_id1: BodyID,
    /// The square of the distance from which the body is cast.
    pub linear_cast_threshold_sq: f32,
    pub max_penetration: f32,
    /// How far the body moves until the hit.
    pub fraction: f32,
    /// The same, with the distance that it can sink into the other body.
    pub fraction_plus_slop: f32,
    // The hit, if `fraction_plus_slop < 1`
    pub contact_normal: Vec3,
    pub contact_point_on2: RVec3,
    pub body_id2: BodyID,
    pub sub_shape_id1: SubShapeID,
    pub sub_shape_id2: SubShapeID,
    pub contact_settings: ContactSettings,
}

impl CCDBody {
    /// A body that did not hit anything yet.
    pub fn new(body_id1: BodyID, delta_position: Vec3, linear_cast_threshold_sq: f32, max_penetration: f32) -> Self {
        Self {
            delta_position,
            body_id1,
            linear_cast_threshold_sq,
            max_penetration,
            fraction: 1.0,
            fraction_plus_slop: 1.0,
            contact_normal: Vec3::zero(),
            contact_point_on2: RVec3::zero(),
            body_id2: BodyID::INVALID,
            sub_shape_id1: SubShapeID::default(),
            sub_shape_id2: SubShapeID::default(),
            contact_settings: ContactSettings::default(),
        }
    }
}

/// The jobs of one kind. They are set before a job can run that removes one of their dependencies.
#[derive(Default)]
pub struct Jobs(OnceLock<Vec<JobHandle>>);

impl Jobs {
    pub fn set(&self, jobs: impl Into<Vec<JobHandle>>) {
        assert!(self.0.set(jobs.into()).is_ok());
    }

    pub fn get(&self) -> &[JobHandle] {
        self.0.get().expect("the job is made before those that start it")
    }

    /// Adds dependencies to each job. They must still have one.
    pub fn add_dependency(&self, count: u32) {
        self.get().iter().for_each(|job| job.add_dependency(count));
    }

    /// Removes a dependency of each job. A job starts when none is left.
    pub fn remove_dependency(&self) {
        JobHandle::remove_dependencies(self.get());
    }
}

/// All jobs of a step, in the order in which they run. Some of them run in parallel.
#[derive(Default)]
pub struct StepJobs {
    pub broad_phase_prepare: Jobs,
    pub step_listeners: Jobs,
    pub determine_active_constraints: Jobs,
    pub apply_gravity: Jobs,
    pub find_collisions: Jobs,
    pub update_broad_phase_finalize: Jobs,
    pub setup_velocity_constraints: Jobs,
    pub build_islands_from_constraints: Jobs,
    pub finalize_islands: Jobs,
    pub body_set_island_index: Jobs,
    pub solve_velocity_constraints: Jobs,
    pub pre_integrate_velocity: Jobs,
    pub integrate_velocity: Jobs,
    pub post_integrate_velocity: Jobs,
    pub resolve_ccd_contacts: Jobs,
    pub solve_position_constraints: Jobs,
    pub contact_removed_callbacks: Jobs,
    pub soft_body_prepare: Jobs,
    /// Made by the job before it, when a soft body is active.
    pub soft_body_simulate: Jobs,
    /// The same.
    pub soft_body_finalize: Jobs,
    /// Empty in the last step.
    pub start_next_step: Jobs,
}
