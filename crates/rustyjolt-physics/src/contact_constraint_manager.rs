// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables, dead_code)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_core::sync::{AtomicU32, Mutex, MutexGuard, RwLock};
use rustyjolt_math::{RVec3, Vec3};
use std::io::Result;
use std::sync::Arc;

/// Calculates friction or restitution of a contact from those of the bodies.
pub type CombineFunction = fn(BodyRef, SubShapeID, BodyRef, SubShapeID) -> f32;

/// The functions of the user for contacts. A step has a copy.
#[derive(Clone)]
#[allow(missing_docs)]
pub struct ContactCallbacks {
    pub listener: Option<Arc<dyn ContactListener>>,
    pub combine_friction: CombineFunction,
    pub combine_restitution: CombineFunction,
}

/// The defaults of C++: friction `sqrt(f1 * f2)` and restitution `max(r1, r2)`.
impl Default for ContactCallbacks {
    fn default() -> Self {
        todo!()
    }
}

impl ContactCallbacks {
    /// Calls [`ContactListener::on_contact_validate`].
    pub fn validate_contact_point(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        base_offset: RVec3,
        result: &CollideShapeResult,
    ) -> ValidateResult {
        todo!()
    }
}

/// What the functions of a [`ContactWriter`] need from the step.
#[derive(Clone, Copy)]
#[allow(missing_docs)]
pub struct ContactContext<'a> {
    pub step: StepContext<'a>,
    pub callbacks: &'a ContactCallbacks,
    pub settings: &'a PhysicsSettings,
    pub gravity: Vec3,
    pub delta_time: f32,
    pub active_bodies: &'a ActiveBodies,
    pub islands: &'a IslandBuilder,
}

/// What a job added.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ContactCounts {
    /// To size the cache of the next step.
    pub num_body_pairs: u32,
    /// To size the cache of the next step.
    pub num_manifolds: u32,
    /// The bits of `EPhysicsUpdateError`.
    pub errors: u32,
}

/// The contacts and the cache with those of the last step.
pub struct ContactConstraintManager {
    max_constraints: u32,
    callbacks: RwLock<ContactCallbacks>,
    /// By job.
    lists: Box<[Mutex<Vec<Contact>>]>,
    /// The handle for each index.
    handles: Box<[AtomicU32]>,
    num_constraints: AtomicU32,
}

impl ContactConstraintManager {
    /// Higher numbers than the limits of C++ are lowered. C++ calls it `Init`.
    pub fn new(max_body_pairs: u32, max_contact_constraints: u32) -> Self {
        todo!()
    }

    /// Changes listener or combine functions.
    pub fn set_callbacks(&self, change: impl FnOnce(&mut ContactCallbacks)) {
        todo!()
    }

    /// The listener and the combine functions.
    pub fn get_callbacks(&self) -> ContactCallbacks {
        todo!()
    }

    /// The maximum number of contacts.
    pub fn get_max_constraints(&self) -> u32 {
        todo!()
    }

    /// Locks what a job that finds contacts needs. `job` is the number of the job, below 32, and `None` for continuous
    /// collision detection. C++ calls it `GetContactAllocator`.
    pub fn begin_job(&self, job: Option<u32>) -> ContactJob<'_> {
        todo!()
    }

    /// Takes the contacts after all jobs that find them. It does not take more than the maximum.
    pub fn take_contacts(&self) -> Contacts {
        todo!()
    }

    /// Gives the memory back for the next step. C++ calls it `RecycleConstraintBuffer`.
    pub fn recycle(&self, contacts: Contacts) {
        todo!()
    }

    /// Writes the impulses into the cache for the next step.
    pub fn store_applied_impulses(&self, contacts: &Contacts, solver: &ContactSolver) {
        todo!()
    }

    /// Calls [`ContactListener::on_contact_solved`] with the impulses in the cache.
    pub fn report_contacts_solved(
        &self,
        context: StepContext,
        callbacks: &ContactCallbacks,
        contacts: &Contacts,
        handles: &[AtomicU32],
        num_to_report: u32,
    ) {
        todo!()
    }

    /// Calls [`ContactListener::on_contact_removed`] and makes this cache the one of the last step. C++ calls it
    /// `FinalizeContactCacheAndCallContactPointRemovedCallbacks`.
    pub fn finalize_cache_and_call_contact_removed(
        &self,
        context: StepContext,
        callbacks: &ContactCallbacks,
        expected_num_body_pairs: u32,
        expected_num_manifolds: u32,
    ) {
        todo!()
    }

    /// See [`PhysicsSystem::were_bodies_in_contact`].
    pub fn were_bodies_in_contact(&self, id1: BodyID, id2: BodyID) -> bool {
        todo!()
    }

    /// Forgets all contacts, after a panic in a step.
    pub fn clear(&self) {
        todo!()
    }

    /// Saves the contacts of the last step.
    pub fn save_state(&self, stream: &mut StateRecorder, filter: Option<&dyn StateRecorderFilter>) -> Result<()> {
        todo!()
    }

    /// Restores them.
    pub fn restore_state(&self, stream: &mut StateRecorder, filter: Option<&dyn StateRecorderFilter>) -> Result<()> {
        todo!()
    }
}

/// The locks of a job that finds contacts.
pub struct ContactJob<'a> {
    manager: &'a ContactConstraintManager,
    contacts: Option<(u32, MutexGuard<'a, Vec<Contact>>)>,
}

impl ContactJob<'_> {
    /// Adds contacts.
    pub fn writer<'b>(&'b mut self, context: ContactContext<'b>) -> ContactWriter<'b> {
        todo!()
    }
}

/// Adds contacts and pairs of bodies to the cache. Each job has its own. C++ calls it `ContactAllocator`.
pub struct ContactWriter<'a> {
    context: ContactContext<'a>,
    manager: &'a ContactConstraintManager,
    contacts: Option<(u32, &'a mut Vec<Contact>)>,
}

impl ContactWriter<'_> {
    /// Uses the contacts of the last step when the bodies did not move relative to each other. Returns true when the
    /// pair is done.
    pub fn get_contacts_from_cache(&mut self, body1: BodyRef, body2: BodyRef) -> bool {
        todo!()
    }

    /// Starts a pair of bodies. False when the cache is full.
    pub fn add_body_pair(&mut self, body1: BodyRef, body2: BodyRef) -> bool {
        todo!()
    }

    /// Adds a contact of the pair that was started last, and calls the listener. The first contact that is not of a
    /// sensor activates the bodies and links them in the island builder; then it clears the flag.
    pub fn add_contact_constraint(
        &mut self,
        activate_and_link_bodies: &mut bool,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
    ) {
        todo!()
    }

    /// For a contact of continuous collision detection: puts it in the cache, and calls the listener.
    pub fn on_ccd_contact_added(
        &mut self,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
    ) -> ContactSettings {
        todo!()
    }

    /// The result of the job.
    pub fn finish(self) -> ContactCounts {
        todo!()
    }
}
