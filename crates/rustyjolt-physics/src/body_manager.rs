// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::bits::invalid;
use crate::body_lock::write;
use crate::physics_lock::{EPhysicsLockTypes, LockScope, PhysicsLockContext};
use crate::*;
use rustyjolt_core::sync::{Mutex, MutexGuard, RwLock, RwLockWriteGuard};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result;
use std::mem::take;
use std::sync::{Arc, PoisonError};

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
    arrays: Arc<BodyArrays>,
    active: ActiveBodies,
    /// Up to 64, by the low bits of the index.
    shards: Box<[RwLock<Shard>]>,
    list: Mutex<BodyList>,
    /// The bodies with a contact cache that is not valid.
    changed: Mutex<Vec<BodyID>>,
    /// The bodies whose collision group a step listener has changed.
    regrouped: Mutex<Vec<BodyID>>,
    layer_interface: Arc<dyn BroadPhaseLayerInterface>,
}

struct BodyList {
    /// By index, up to the highest that was ever in use. Invalid when the index is free.
    ids: Vec<BodyID>,
    /// The last one is used first, as in C++.
    free: Vec<u32>,
    sequence_numbers: Box<[u8]>,
}

/// The guards of some shards.
pub(crate) struct ShardLocks<G> {
    /// A bit for each shard that is locked, as `MutexMask` of C++.
    mask: u64,
    pub guards: Vec<G>,
}

impl<G> ShardLocks<G> {
    /// The place of a shard in `guards`.
    pub fn place(&self, shard: usize) -> Option<usize> {
        let bit = 1 << shard;
        (self.mask & bit != 0).then(|| (self.mask & (bit - 1)).count_ones() as usize)
    }
}

impl BodyList {
    fn has(&self, id: BodyID) -> bool {
        !id.is_invalid() && self.ids.get(id.get_index() as usize) == Some(&id)
    }
}

/// Restores a body and returns if it must be active.
fn restore_body(body: &mut BodyMut, stream: &mut StateRecorder) -> Result<bool> {
    let mut is_active = body.as_ref().is_active();
    is_active.restore_binary_state(&mut StreamIn::without_factory(stream))?;
    // A body that can move can be static at this moment. Then it is static and active until its motion type changes
    if is_active && !body.as_ref().can_be_kinematic_or_dynamic() {
        return Err(invalid("A body that is always static cannot be active"));
    }
    body.restore_state(stream)?;
    Ok(is_active)
}

impl BodyManager {
    /// `num_body_mutexes` is rounded up to a power of 2 of at most 64; 0 selects a number for this machine. C++ calls
    /// it `Init`.
    pub fn new(max_bodies: u32, num_body_mutexes: u32, layer_interface: Arc<dyn BroadPhaseLayerInterface>) -> Self {
        let n = match num_body_mutexes {
            0 => 2 * std::thread::available_parallelism().map_or(1, |n| n.get() as u32),
            n => n,
        };
        let num_shards = n.min(64).next_power_of_two();
        Self {
            arrays: Arc::new(BodyArrays::new(max_bodies)),
            active: ActiveBodies::new(max_bodies),
            shards: (0..num_shards).map(|_| RwLock::new(Shard::new())).collect(),
            list: Mutex::new(BodyList {
                ids: Vec::new(),
                free: Vec::new(),
                sequence_numbers: vec![0; max_bodies as usize].into(),
            }),
            changed: Mutex::new(Vec::new()),
            regrouped: Mutex::new(Vec::new()),
            layer_interface,
        }
    }

    fn lock_list(&self) -> (MutexGuard<'_, BodyList>, LockScope) {
        let scope = self.lock_context().lock(EPhysicsLockTypes::BodiesList);
        (self.list.lock().unwrap_or_else(PoisonError::into_inner), scope)
    }

    fn ids(&self) -> Vec<BodyID> {
        self.lock_list().0.ids.iter().copied().filter(|id| !id.is_invalid()).collect()
    }

    pub(crate) fn shard_index(&self, index: u32) -> usize {
        index as usize & (self.shards.len() - 1)
    }

    /// Locks the shards of these bodies in ascending order.
    pub(crate) fn lock_shards<'s, G>(&'s self, ids: &[BodyID], lock: impl Fn(&'s RwLock<Shard>) -> G) -> ShardLocks<G> {
        let valid = ids.iter().filter(|id| !id.is_invalid());
        let mask = valid.fold(0_u64, |mask, id| mask | 1 << self.shard_index(id.get_index()));
        let mut guards = Vec::with_capacity(mask.count_ones() as usize);
        let mut rest = mask;
        while rest != 0 {
            guards.push(lock(&self.shards[rest.trailing_zeros() as usize]));
            rest &= rest - 1;
        }
        ShardLocks { mask, guards }
    }

    /// Puts a body at the free index of `id`. The caller has the scope of `PerBody`.
    fn store(&self, mut list: (MutexGuard<'_, BodyList>, LockScope), body: Body, id: BodyID) {
        let index = id.get_index();
        let (arrays, cold) = body.into_parts();
        self.arrays.copy(index, &arrays, 0);
        list.0.ids[index as usize] = id;
        // The order of the locks does not allow to have both. Until the end of this function the ID has no body.
        drop(list);
        let (slot, mut shard) = (self.slot(index), write(self.shard(index)));
        if shard.len() <= slot {
            shard.resize_with(slot + 1, || None);
        }
        shard[slot] = Some(ColdBody { id, ..cold });
    }

    /// Takes bodies out and calls `convert` with their indices before these are free.
    fn take_bodies<T>(&self, function: &str, ids: &[BodyID], convert: impl Fn(u32, ColdBody) -> T) -> Vec<Option<T>> {
        self.lock_context().check(function);
        if ids.is_empty() {
            return Vec::new();
        }
        let _scope = self.lock_context().lock(EPhysicsLockTypes::PerBody);
        let mut shards = self.lock_shards(ids, write);
        let mut list = self.lock_list();
        let take = |&id: &BodyID| {
            let index = id.get_index();
            let place = shards.place(self.shard_index(index))?;
            let place = shards.guards[place].get_mut(self.slot(index))?;
            place.as_ref().filter(|cold| cold.id == id)?;
            // The list of active bodies and the broad phase must never have an old ID
            let is_in_use = self.arrays.get_index_in_active_bodies(index) != BodyArrays::INACTIVE_INDEX
                || self.arrays.get_flag(index, body_flags::IS_IN_BROAD_PHASE);
            debug_assert!(!is_in_use, "remove the body from the world first");
            let cold = place.take_if(|_| !is_in_use)?;
            list.0.ids[index as usize] = BodyID::INVALID;
            list.0.free.push(index);
            Some(convert(index, cold))
        };
        ids.iter().map(take).collect()
    }

    /// For the lock checks.
    pub fn lock_context(&self) -> PhysicsLockContext {
        self.active.lock_context()
    }

    /// The hot and warm data.
    pub fn arrays(&self) -> &Arc<BodyArrays> {
        &self.arrays
    }

    /// The lists of active bodies.
    pub fn active_bodies(&self) -> &ActiveBodies {
        &self.active
    }

    /// The number of bodies.
    pub fn get_num_bodies(&self) -> u32 {
        self.lock_context().check("BodyManager::get_num_bodies");
        let list = self.lock_list().0;
        (list.ids.len() - list.free.len()) as u32
    }

    /// The maximum number of bodies.
    pub fn get_max_bodies(&self) -> u32 {
        self.arrays.len()
    }

    /// Counts the bodies.
    pub fn get_body_stats(&self) -> BodyStats {
        let ids = self.get_body_ids();
        let mut stats =
            BodyStats { num_bodies: ids.len() as u32, max_bodies: self.get_max_bodies(), ..Default::default() };
        for index in ids.into_iter().map(BodyID::get_index) {
            let (count, active) = match (self.arrays.get_body_type(index), self.arrays.get_motion_type(index)) {
                (EBodyType::SoftBody, _) => (&mut stats.num_soft_bodies, &mut stats.num_active_soft_bodies),
                (_, EMotionType::Dynamic) => (&mut stats.num_bodies_dynamic, &mut stats.num_active_bodies_dynamic),
                (_, EMotionType::Kinematic) => {
                    (&mut stats.num_bodies_kinematic, &mut stats.num_active_bodies_kinematic)
                }
                (_, EMotionType::Static) => {
                    stats.num_bodies_static += 1;
                    continue;
                }
            };
            *count += 1;
            *active += u32::from(self.arrays.get_index_in_active_bodies(index) != BodyArrays::INACTIVE_INDEX);
        }
        stats
    }

    /// Gives each object layer a broad phase layer.
    pub fn get_broad_phase_layer_interface(&self) -> &Arc<dyn BroadPhaseLayerInterface> {
        &self.layer_interface
    }

    /// Gives the body an ID. `Err` returns the body when the maximum is reached.
    ///
    /// The new body needs a lock. In C++ this thread can have another body locked, but here it panics. A thread that has
    /// a body locked must also not wait for a thread that adds or removes a body: both can wait forever.
    pub fn add_body(&self, body: Body) -> std::result::Result<BodyID, Body> {
        self.lock_context().check("BodyManager::add_body");
        let _scope = self.lock_context().lock(EPhysicsLockTypes::PerBody);
        let mut list = self.lock_list();
        let index = match list.0.free.pop() {
            Some(index) => index,
            None if list.0.ids.len() < self.arrays.len() as usize => {
                list.0.ids.push(BodyID::INVALID);
                list.0.ids.len() as u32 - 1
            }
            None => return Err(body),
        };
        let sequence_number = &mut list.0.sequence_numbers[index as usize];
        *sequence_number = sequence_number.wrapping_add(1);
        let id = BodyID::with_sequence_number(index, *sequence_number);
        self.store(list, body, id);
        Ok(id)
    }

    /// As [`add_body`](Self::add_body), with an ID of the caller. Also `Err` when a body has its index.
    pub fn add_body_with_custom_id(&self, body: Body, id: BodyID) -> std::result::Result<(), Body> {
        self.lock_context().check("BodyManager::add_body_with_custom_id");
        let _scope = self.lock_context().lock(EPhysicsLockTypes::PerBody);
        let index = id.get_index();
        if id.get_index_and_sequence_number() & BodyID::BROAD_PHASE_BIT != 0 || index >= self.arrays.len() {
            return Err(body);
        }
        let mut lock = self.lock_list();
        let list = &mut *lock.0;
        let end = list.ids.len() as u32;
        if index < end {
            // If the index is not free, a body has it
            let Some(place) = list.free.iter().rposition(|&free| free == index) else { return Err(body) };
            list.free.remove(place);
        } else {
            list.free.extend(end..index);
            list.ids.resize(index as usize + 1, BodyID::INVALID);
        }
        list.sequence_numbers[index as usize] = id.get_sequence_number();
        self.store(lock, body, id);
        Ok(())
    }

    /// Takes bodies out, `None` for an ID without body. They must not be active or in the broad phase: that panics in a
    /// debug build, and else they stay and give `None`. The rule for locks is that of [`add_body`](Self::add_body).
    pub fn remove_bodies(&self, ids: &[BodyID]) -> Vec<Option<Body>> {
        self.take_bodies("BodyManager::remove_bodies", ids, |index, cold| Body::from_parts(&self.arrays, index, cold))
    }

    /// As [`remove_bodies`](Self::remove_bodies), and destroys the bodies.
    pub fn destroy_bodies(&self, ids: &[BodyID]) {
        // Shapes and filters of the user are dropped after the locks
        self.take_bodies("BodyManager::destroy_bodies", ids, |_, cold| cold);
    }

    /// The IDs of all bodies, by index.
    pub fn get_body_ids(&self) -> Vec<BodyID> {
        self.lock_context().check("BodyManager::get_body_ids");
        self.ids()
    }

    /// As [`ActiveBodies::activate`], for bodies that the caller has locked for writing: `[body.as_step()]` or
    /// [`BodyLockMultiWrite::steps`].
    pub fn activate_bodies<'a>(&self, bodies: impl IntoIterator<Item = BodyStep<'a>>) {
        self.lock_context().check("BodyManager::activate_bodies");
        self.active.activate_each(&self.arrays, bodies.into_iter());
    }

    /// As [`ActiveBodies::deactivate`], for bodies that the caller has locked, see
    /// [`activate_bodies`](Self::activate_bodies).
    pub fn deactivate_bodies<'a>(&self, bodies: impl IntoIterator<Item = BodyStep<'a>>) {
        self.lock_context().check("BodyManager::deactivate_bodies");
        self.active.deactivate_each(&self.arrays, bodies.into_iter().map(|body| body.get_id()));
    }

    /// Locks bodies.
    pub fn body_lock_interface(&self) -> BodyLockInterface<'_> {
        BodyLockInterface::new(self)
    }

    /// The lock for the body with this index. Its slot is [`slot`](Self::slot). C++ calls it `GetMutexForBody`.
    pub fn shard(&self, index: u32) -> &RwLock<Shard> {
        &self.shards[self.shard_index(index)]
    }

    /// All locks. Lock several of them in ascending order.
    pub fn shards(&self) -> &[RwLock<Shard>] {
        &self.shards
    }

    /// The place of a body in its shard.
    pub fn slot(&self, index: u32) -> usize {
        index as usize >> self.shards.len().trailing_zeros()
    }

    /// Locks all bodies for writing. A thread that adds or removes a body then waits, but other functions that only need
    /// the list of bodies do not. C++ calls it `LockAllBodies`, and it also locks the list.
    pub fn lock_all_bodies(&self) -> BodiesLock<'_> {
        self.lock_context().check("BodyManager::lock_all_bodies");
        let scope = self.lock_context().lock(EPhysicsLockTypes::PerBody);
        let mut shards = self.shards.iter().map(write).collect::<Vec<_>>();
        let cold = ColdShards::new(shards.iter_mut().map(|shard| take(&mut **shard)).collect());
        BodiesLock { manager: self, shards, cold, _scope: scope }
    }

    /// The next step does not use the contacts of the last step for this body.
    pub fn invalidate_contact_cache_for_body(&self, body: BodyStep) {
        // The first time the body also goes to a list, to undo it after the next step
        if body.invalidate_contact_cache_internal() {
            self.changed.lock().unwrap_or_else(PoisonError::into_inner).push(body.get_id());
        }
    }

    /// Changes the collision group of a body in a step.
    pub(crate) fn set_collision_group_in_step(&self, body: BodyStep, group: CollisionGroup) {
        if *body.get_collision_group() != group && body.push_collision_group(group) {
            self.regrouped.lock().unwrap_or_else(PoisonError::into_inner).push(body.get_id());
        }
    }

    /// The opposite, for all bodies. The step calls it.
    pub fn validate_contact_cache_for_all_bodies(&self) {
        let changed = take(&mut *self.changed.lock().unwrap_or_else(PoisonError::into_inner));
        // The step has higher locks now, but a thread that has the list never waits for another lock
        let list = self.list.lock().unwrap_or_else(PoisonError::into_inner);
        for id in changed.into_iter().filter(|&id| list.has(id)) {
            self.arrays.set_flag(id.get_index(), body_flags::INVALIDATE_CONTACT_CACHE, false);
        }
    }

    /// For assertions: the bounding boxes of all active bodies are correct.
    pub fn validate_active_body_bounds(&self, bodies: Bodies) {
        if cfg!(debug_assertions) {
            for body_type in [EBodyType::RigidBody, EBodyType::SoftBody] {
                let ids = self.active.get_active_bodies(body_type);
                ids.into_iter().for_each(|id| bodies.get(id.get_index()).validate_cached_bounds());
            }
        }
    }

    /// Saves the state of the bodies.
    pub fn save_state(
        &self,
        bodies: Bodies,
        stream: &mut StateRecorder,
        filter: Option<&dyn StateRecorderFilter>,
    ) -> Result<()> {
        let in_world =
            self.ids().into_iter().filter_map(|id| bodies.try_get(id)).filter(|body| body.is_in_broad_phase());
        let saved: Vec<BodyRef> =
            in_world.filter(|&body| filter.is_none_or(|filter| filter.should_save_body(body))).collect();
        (saved.len() as u32).save_binary_state(stream)?;
        for body in saved {
            body.get_id().save_binary_state(stream)?;
            self.save_body_state(body, stream)?;
        }
        Ok(())
    }

    /// Restores the state of the bodies that were saved. `Err` when one does not exist.
    pub fn restore_state(&self, bodies: &mut BodiesLock, stream: &mut StateRecorder) -> Result<()> {
        // For the validation: what `save_state` would write now
        let mut current = Vec::new();
        if stream.is_validating {
            current = self.ids();
            current.retain(|&id| bodies.bodies().try_get(id).is_some_and(BodyRef::is_in_broad_phase));
        }
        let mut num_bodies = current.len() as u32;
        num_bodies.restore_binary_state(&mut StreamIn::without_factory(stream))?;

        let (mut activate, mut deactivate) = (Vec::new(), Vec::new());
        for i in 0..num_bodies as usize {
            let mut id = current.get(i).copied().unwrap_or_default();
            id.restore_binary_state(&mut StreamIn::without_factory(stream))?;
            let mut body = bodies.body_mut(id).ok_or_else(|| invalid("The state has a body that does not exist"))?;
            let was_active = body.as_ref().is_active();
            match restore_body(&mut body, stream)? {
                is_active if is_active == was_active => {}
                true => activate.push(id),
                false => deactivate.push(id),
            }
        }
        self.active.restore(&self.arrays, &activate, &deactivate);
        Ok(())
    }

    /// Saves one body.
    pub fn save_body_state(&self, body: BodyRef, stream: &mut StateRecorder) -> Result<()> {
        body.is_active().save_binary_state(stream)?;
        body.save_state(stream)
    }

    /// Restores one body and activates or deactivates it. The broad phase does not change.
    pub fn restore_body_state(&self, body: &mut BodyMut, stream: &mut StateRecorder) -> Result<()> {
        let (id, was_active) = (body.as_ref().get_id(), body.as_ref().is_active());
        match restore_body(body, stream)? {
            is_active if is_active == was_active => {}
            true => self.active.restore(&self.arrays, &[id], &[]),
            false => self.active.restore(&self.arrays, &[], &[id]),
        }
        Ok(())
    }
}

/// All bodies are locked for writing. The cold data is moved out of the shards, and `drop` moves it back.
pub struct BodiesLock<'a> {
    manager: &'a BodyManager,
    shards: Vec<RwLockWriteGuard<'a, Shard>>,
    cold: ColdShards,
    _scope: LockScope,
}

impl BodiesLock<'_> {
    /// Reads bodies.
    pub fn bodies(&self) -> Bodies<'_> {
        Bodies::new(&self.manager.arrays, &self.cold)
    }

    /// Changes a body.
    pub fn body_mut(&mut self, id: BodyID) -> Option<BodyMut<'_>> {
        let cold = self.cold.get_mut(id.get_index()).filter(|cold| cold.id == id)?;
        Some(BodyMut::new(id.get_index(), &self.manager.arrays, cold))
    }

    /// Takes the data for the jobs of a step. Give it back with [`put_cold`](Self::put_cold), also after a panic.
    pub fn take_cold(&mut self) -> ColdShards {
        take(&mut self.cold)
    }

    /// See [`take_cold`](Self::take_cold).
    pub fn put_cold(&mut self, cold: ColdShards) {
        self.cold = cold;
        for id in take(&mut *self.manager.regrouped.lock().unwrap_or_else(PoisonError::into_inner)) {
            if let Some(body) = self.cold.get_mut(id.get_index()) {
                body.collision_group.settle();
            }
        }
    }
}

impl Drop for BodiesLock<'_> {
    fn drop(&mut self) {
        let cold = take(&mut self.cold).into_shards();
        self.shards.iter_mut().zip(cold).for_each(|(shard, cold)| **shard = cold);
    }
}
