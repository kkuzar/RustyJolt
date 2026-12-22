// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![allow(dead_code)] // Step 0: remove it when the callers exist
//! What the jobs of an update share. C++ calls it `PhysicsUpdateContext`.

use super::{Options, SystemShared};
use crate::*;
use rustyjolt_core::JobHandle;
use rustyjolt_core::sync::{AtomicU32, Mutex, RwLock};
use rustyjolt_math::{RVec3, Vec3};
use std::sync::{Arc, OnceLock};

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
    pub fn bodies(&self) -> Bodies<'_> {
        Bodies::new(self.shared.bodies.arrays(), &self.cold)
    }

    pub fn active_bodies(&self) -> &ActiveBodies {
        self.shared.bodies.active_bodies()
    }

    pub fn context(&self) -> StepContext<'_> {
        StepContext::new(self.bodies(), &*self.shared.broad_phase, &self.shared.contacts)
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

/// One collision step.
#[derive(Default)]
pub struct Step {
    /// The place in [`StepWorld::steps`].
    pub index: u32,
    pub is_first: bool,
    pub is_last: bool,
    pub broad_phase_update: Mutex<Option<UpdateState>>,
    /// Only these get gravity: the first of the list of active bodies.
    pub num_active_bodies_at_step_start: AtomicU32,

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

    /// Places in [`StepWorld::constraints`]. The jobs that find them add to the first, and the last of these jobs sets
    /// the second.
    pub found_active_constraints: Mutex<Vec<u32>>,
    pub active_constraints: OnceLock<Vec<u32>>,
    /// For [`IslandBuilder::finalize`].
    pub constraint_links: OnceLock<Vec<u32>>,

    pub body_pairs: super::body_pair_queue::BodyPairQueues,
    /// A bit for each [`JobFindCollisions`](super::find_collisions) that runs.
    pub active_find_collision_jobs: Padded,
    pub num_body_pairs: AtomicU32,
    pub num_manifolds: AtomicU32,

    /// Set by the job that finalizes the islands. The next step gives the memory back to the manager.
    pub contacts: RwLock<Contacts>,
    pub islands: OnceLock<Islands>,
    pub splitter: OnceLock<LargeIslandSplitter>,
    /// By batch of the splitter: the memory of the batch between two iterations.
    pub batches: OnceLock<Box<[Mutex<ContactSolver>]>>,

    /// The bodies for continuous collision detection, found by the jobs that integrate.
    pub found_ccd_bodies: Mutex<Vec<CCDBody>>,
    /// The same, set after these jobs.
    pub ccd_bodies: OnceLock<Vec<Mutex<CCDBody>>>,

    pub jobs: OnceLock<StepJobs>,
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

/// The jobs that start other jobs or wait for a number of jobs that is not known before.
pub struct StepJobs {
    pub find_collisions: Vec<JobHandle>,
    pub update_broad_phase_finalize: JobHandle,
    pub finalize_islands: JobHandle,
    pub body_set_island_index: JobHandle,
    pub solve_velocity_constraints: Vec<JobHandle>,
    pub pre_integrate_velocity: JobHandle,
    pub integrate_velocity: Vec<JobHandle>,
    pub post_integrate_velocity: JobHandle,
    pub resolve_ccd_contacts: JobHandle,
    pub contact_removed_callbacks: JobHandle,
    pub solve_position_constraints: Vec<JobHandle>,
    /// `None` in the last step.
    pub start_next_step: Option<JobHandle>,
}
