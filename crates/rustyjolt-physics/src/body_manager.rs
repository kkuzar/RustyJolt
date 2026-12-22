// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables, dead_code)] // Step 0: remove it with the last `todo!()` of this file

use crate::physics_lock::PhysicsLockContext;
use crate::*;
use rustyjolt_core::sync::{Mutex, RwLock, RwLockWriteGuard};
use std::io::Result;
use std::sync::Arc;

/// The number of bodies of each kind.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[allow(missing_docs)]
pub struct BodyStats {
    pub num_bodies: u32,
    pub max_bodies: u32,
    pub num_bodies_static: u32,
    pub num_bodies_dynamic: u32,
    pub num_active_bodies_dynamic: u32,
    pub num_bodies_kinematic: u32,
    pub num_active_bodies_kinematic: u32,
    pub num_soft_bodies: u32,
    pub num_active_soft_bodies: u32,
}

/// All bodies, their IDs and their locks. For the application there is [`BodyInterface`].
pub struct BodyManager {
    context: PhysicsLockContext,
    arrays: Arc<BodyArrays>,
    active: ActiveBodies,
    /// Up to 64, by the low bits of the index.
    shards: Box<[RwLock<Shard>]>,
    list: Mutex<BodyList>,
    /// The bodies with a contact cache that is not valid.
    changed: Mutex<Vec<BodyID>>,
    layer_interface: Arc<dyn BroadPhaseLayerInterface>,
}

#[derive(Default)]
struct BodyList {
    num_bodies: u32,
    /// The number of indices that were ever in use.
    end: u32,
    /// The last one is used first, as in C++.
    free: Vec<u32>,
    sequence_numbers: Vec<u8>,
}

impl BodyManager {
    /// `num_body_mutexes` is rounded up to a power of 2 of at most 64; 0 selects a number for this machine. C++ calls
    /// it `Init`.
    pub fn new(max_bodies: u32, num_body_mutexes: u32, layer_interface: Arc<dyn BroadPhaseLayerInterface>) -> Self {
        todo!()
    }

    /// For the lock checks.
    pub fn lock_context(&self) -> PhysicsLockContext {
        todo!()
    }

    /// The hot and warm data.
    pub fn arrays(&self) -> &Arc<BodyArrays> {
        todo!()
    }

    /// The lists of active bodies.
    pub fn active_bodies(&self) -> &ActiveBodies {
        todo!()
    }

    /// The number of bodies.
    pub fn get_num_bodies(&self) -> u32 {
        todo!()
    }

    /// The maximum number of bodies.
    pub fn get_max_bodies(&self) -> u32 {
        todo!()
    }

    /// Counts the bodies.
    pub fn get_body_stats(&self) -> BodyStats {
        todo!()
    }

    /// Gives each object layer a broad phase layer.
    pub fn get_broad_phase_layer_interface(&self) -> &Arc<dyn BroadPhaseLayerInterface> {
        todo!()
    }

    /// Gives the body an ID. `Err` returns the body when the maximum is reached.
    pub fn add_body(&self, body: Body) -> std::result::Result<BodyID, Body> {
        todo!()
    }

    /// As [`add_body`](Self::add_body), with an ID of the caller. Also `Err` when a body has its index.
    pub fn add_body_with_custom_id(&self, body: Body, id: BodyID) -> std::result::Result<(), Body> {
        todo!()
    }

    /// Takes bodies out, `None` for an ID without body. They must not be in the broad phase.
    pub fn remove_bodies(&self, ids: &[BodyID]) -> Vec<Option<Body>> {
        todo!()
    }

    /// Removes and destroys bodies. They must not be in the broad phase.
    pub fn destroy_bodies(&self, ids: &[BodyID]) {
        todo!()
    }

    /// The IDs of all bodies, by index.
    pub fn get_body_ids(&self) -> Vec<BodyID> {
        todo!()
    }

    /// As [`ActiveBodies::activate`], but it also ignores old IDs. The caller has the bodies locked.
    pub fn activate_bodies(&self, ids: &[BodyID]) {
        todo!()
    }

    /// As [`ActiveBodies::deactivate`]. The caller has the bodies locked.
    pub fn deactivate_bodies(&self, ids: &[BodyID]) {
        todo!()
    }

    /// Locks bodies.
    pub fn body_lock_interface(&self) -> BodyLockInterface<'_> {
        todo!()
    }

    /// The lock for the body with this index. Its slot is [`slot`](Self::slot). C++ calls it `GetMutexForBody`.
    pub fn shard(&self, index: u32) -> &RwLock<Shard> {
        todo!()
    }

    /// All locks. Lock several of them in ascending order.
    pub fn shards(&self) -> &[RwLock<Shard>] {
        todo!()
    }

    /// The place of a body in its shard.
    pub fn slot(&self, index: u32) -> usize {
        todo!()
    }

    /// Locks all bodies and the list of bodies for writing.
    pub fn lock_all_bodies(&self) -> BodiesLock<'_> {
        todo!()
    }

    /// The next step does not use the contacts of the last step for this body.
    pub fn invalidate_contact_cache_for_body(&self, body: BodyStep) {
        todo!()
    }

    /// The opposite, for all bodies. The step calls it.
    pub fn validate_contact_cache_for_all_bodies(&self) {
        todo!()
    }

    /// For assertions: the bounding boxes of all active bodies are correct.
    pub fn validate_active_body_bounds(&self, bodies: Bodies) {
        todo!()
    }

    /// Saves the state of the bodies.
    pub fn save_state(
        &self,
        bodies: Bodies,
        stream: &mut StateRecorder,
        filter: Option<&dyn StateRecorderFilter>,
    ) -> Result<()> {
        todo!()
    }

    /// Restores the state of the bodies that were saved. `Err` when one does not exist.
    pub fn restore_state(&self, bodies: &mut BodiesLock, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }

    /// Saves one body.
    pub fn save_body_state(&self, body: BodyRef, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }

    /// Restores one body and activates or deactivates it. The broad phase does not change.
    pub fn restore_body_state(&self, body: &mut BodyMut, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }
}

/// All bodies are locked for writing. The cold data is moved out of the shards, and `drop` moves it back.
pub struct BodiesLock<'a> {
    manager: &'a BodyManager,
    shards: Vec<RwLockWriteGuard<'a, Shard>>,
    cold: ColdShards,
}

impl BodiesLock<'_> {
    /// Reads bodies.
    pub fn bodies(&self) -> Bodies<'_> {
        todo!()
    }

    /// Changes a body.
    pub fn body_mut(&mut self, id: BodyID) -> Option<BodyMut<'_>> {
        todo!()
    }

    /// Takes the data for the jobs of a step. Give it back with [`put_cold`](Self::put_cold), also after a panic.
    pub fn take_cold(&mut self) -> ColdShards {
        todo!()
    }

    /// See [`take_cold`](Self::take_cold).
    pub fn put_cold(&mut self, cold: ColdShards) {
        todo!()
    }
}

impl Drop for BodiesLock<'_> {
    fn drop(&mut self) {
        todo!()
    }
}
