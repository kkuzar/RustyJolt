// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::body_manager::ShardLocks;
use crate::physics_lock::{EPhysicsLockTypes::PerBody, LockScope, PhysicsLockContext};
use crate::*;
use rustyjolt_core::sync::{RwLock, RwLockReadGuard, RwLockWriteGuard};
use std::sync::PoisonError;

fn read(shard: &RwLock<Shard>) -> RwLockReadGuard<'_, Shard> {
    shard.read().unwrap_or_else(PoisonError::into_inner)
}

pub(crate) fn write(shard: &RwLock<Shard>) -> RwLockWriteGuard<'_, Shard> {
    shard.write().unwrap_or_else(PoisonError::into_inner)
}

fn find(shard: &Shard, slot: usize, id: BodyID) -> Option<&ColdBody> {
    shard.get(slot)?.as_ref().filter(|cold| cold.id == id)
}

fn find_mut(shard: &mut Shard, slot: usize, id: BodyID) -> Option<&mut ColdBody> {
    shard.get_mut(slot)?.as_mut().filter(|cold| cold.id == id)
}

/// Locks bodies, to use them outside of [`BodyInterface`]. A lock also blocks other bodies, so hold it for a short time
/// and take only one at once: use a multi lock for several bodies.
///
/// In a callback of a step use the context of the callback, because these functions panic there. A second lock in the
/// same thread also panics.
#[derive(Clone, Copy)]
pub struct BodyLockInterface<'s> {
    manager: &'s BodyManager,
}

impl<'s> BodyLockInterface<'s> {
    /// Locks the bodies of `manager`.
    pub fn new(manager: &'s BodyManager) -> Self {
        Self { manager }
    }

    pub(crate) fn context(&self) -> PhysicsLockContext {
        self.manager.lock_context()
    }

    /// Locks a body for reading. `None` when it does not exist.
    pub fn read(&self, id: BodyID) -> Option<BodyLockRead<'s>> {
        self.read_for("BodyLockInterface::read", id)
    }

    /// `function` is the name for the message when this would be a deadlock.
    pub(crate) fn read_for(&self, function: &str, id: BodyID) -> Option<BodyLockRead<'s>> {
        self.manager.lock_context().check(function);
        let scope = self.manager.lock_context().lock(PerBody);
        let (slot, shard) = (self.manager.slot(id.get_index()), read(self.manager.shard(id.get_index())));
        find(&shard, slot, id)?;
        Some(BodyLockRead { manager: self.manager, id, shard, _scope: scope })
    }

    /// Locks a body for writing. `None` when it does not exist.
    pub fn write(&self, id: BodyID) -> Option<BodyLockWrite<'s>> {
        self.write_for("BodyLockInterface::write", id)
    }

    /// `function` is the name for the message when this would be a deadlock.
    pub(crate) fn write_for(&self, function: &str, id: BodyID) -> Option<BodyLockWrite<'s>> {
        self.manager.lock_context().check(function);
        let scope = self.manager.lock_context().lock(PerBody);
        let (slot, shard) = (self.manager.slot(id.get_index()), write(self.manager.shard(id.get_index())));
        find(&shard, slot, id)?;
        Some(BodyLockWrite { manager: self.manager, id, shard, _scope: scope })
    }

    /// Locks bodies for reading.
    pub fn read_multi(&self, ids: &[BodyID]) -> BodyLockMultiRead<'s> {
        self.read_multi_for("BodyLockInterface::read_multi", ids)
    }

    /// `function` is the name for the message when this would be a deadlock.
    pub(crate) fn read_multi_for(&self, function: &str, ids: &[BodyID]) -> BodyLockMultiRead<'s> {
        self.manager.lock_context().check(function);
        let scope = self.manager.lock_context().lock(PerBody);
        let shards = self.manager.lock_shards(ids, read);
        BodyLockMultiRead { manager: self.manager, ids: ids.into(), shards, _scope: scope }
    }

    /// Locks bodies for writing.
    pub fn write_multi(&self, ids: &[BodyID]) -> BodyLockMultiWrite<'s> {
        self.write_multi_for("BodyLockInterface::write_multi", ids)
    }

    /// `function` is the name for the message when this would be a deadlock.
    pub(crate) fn write_multi_for(&self, function: &str, ids: &[BodyID]) -> BodyLockMultiWrite<'s> {
        self.manager.lock_context().check(function);
        let scope = self.manager.lock_context().lock(PerBody);
        let shards = self.manager.lock_shards(ids, write);
        BodyLockMultiWrite { manager: self.manager, ids: ids.into(), shards, _scope: scope }
    }
}

/// A body that is locked for reading.
pub struct BodyLockRead<'s> {
    manager: &'s BodyManager,
    id: BodyID,
    shard: RwLockReadGuard<'s, Shard>,
    _scope: LockScope,
}

impl BodyLockRead<'_> {
    /// The body.
    pub fn body(&self) -> BodyRef<'_> {
        let index = self.id.get_index();
        let cold = find(&self.shard, self.manager.slot(index), self.id).expect("found by `read`");
        BodyRef::new(index, self.manager.arrays(), cold)
    }
}

/// A body that is locked for writing.
pub struct BodyLockWrite<'s> {
    manager: &'s BodyManager,
    id: BodyID,
    shard: RwLockWriteGuard<'s, Shard>,
    _scope: LockScope,
}

impl BodyLockWrite<'_> {
    /// The body.
    pub fn body(&mut self) -> BodyMut<'_> {
        let index = self.id.get_index();
        let cold = find_mut(&mut self.shard, self.manager.slot(index), self.id).expect("found by `write`");
        BodyMut::new(index, self.manager.arrays(), cold)
    }
}

/// Bodies that are locked for reading.
pub struct BodyLockMultiRead<'s> {
    manager: &'s BodyManager,
    ids: Vec<BodyID>,
    shards: ShardLocks<RwLockReadGuard<'s, Shard>>,
    _scope: LockScope,
}

impl BodyLockMultiRead<'_> {
    /// The body with ID number `i`. `None` when it does not exist.
    pub fn body(&self, i: usize) -> Option<BodyRef<'_>> {
        let (id, index) = (self.ids[i], self.ids[i].get_index());
        let shard = &self.shards.guards[self.shards.place(self.manager.shard_index(index))?];
        Some(BodyRef::new(index, self.manager.arrays(), find(shard, self.manager.slot(index), id)?))
    }
}

/// Bodies that are locked for writing.
pub struct BodyLockMultiWrite<'s> {
    manager: &'s BodyManager,
    ids: Vec<BodyID>,
    shards: ShardLocks<RwLockWriteGuard<'s, Shard>>,
    _scope: LockScope,
}

impl BodyLockMultiWrite<'_> {
    /// The body with ID number `i`. `None` when it does not exist.
    pub fn body(&mut self, i: usize) -> Option<BodyMut<'_>> {
        let (id, index) = (self.ids[i], self.ids[i].get_index());
        let place = self.shards.place(self.manager.shard_index(index))?;
        let shard = &mut self.shards.guards[place];
        Some(BodyMut::new(index, self.manager.arrays(), find_mut(shard, self.manager.slot(index), id)?))
    }

    /// The bodies that exist, for [`BodyManager::activate_bodies`].
    pub fn steps(&self) -> impl Iterator<Item = BodyStep<'_>> {
        self.ids.iter().filter_map(|&id| {
            let index = id.get_index();
            let shard = &self.shards.guards[self.shards.place(self.manager.shard_index(index))?];
            let cold = find(shard, self.manager.slot(index), id)?;
            Some(BodyStep::new(BodyRef::new(index, self.manager.arrays(), cold)))
        })
    }

    /// Two bodies at the same time. `None` when one does not exist or when they are the same.
    pub fn two<'a>(&'a mut self, i: usize, j: usize) -> Option<[BodyMut<'a>; 2]> {
        let ids = [self.ids[i], self.ids[j]];
        let place = |id: BodyID| self.shards.place(self.manager.shard_index(id.get_index()));
        let (shards, slots) = ([place(ids[0])?, place(ids[1])?], ids.map(|id| self.manager.slot(id.get_index())));
        let [cold_a, cold_b] = if shards[0] == shards[1] {
            self.shards.guards[shards[0]].get_disjoint_mut(slots).ok()?
        } else {
            let [a, b] = self.shards.guards.get_disjoint_mut(shards).ok()?;
            [a.get_mut(slots[0])?, b.get_mut(slots[1])?]
        };
        let body = |id: BodyID, cold: &'a mut Option<ColdBody>| {
            let cold = cold.as_mut().filter(|cold| cold.id == id)?;
            Some(BodyMut::new(id.get_index(), self.manager.arrays(), cold))
        };
        Some([body(ids[0], cold_a)?, body(ids[1], cold_b)?])
    }
}
