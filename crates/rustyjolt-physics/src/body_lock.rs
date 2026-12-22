// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::physics_lock::{EPhysicsLockTypes::PerBody, LockScope};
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
/// In a callback of a step use the context of the callback, because these functions panic there. In a debug build a second
/// lock in the same thread also panics.
#[derive(Clone, Copy)]
pub struct BodyLockInterface<'s> {
    manager: &'s BodyManager,
}

impl<'s> BodyLockInterface<'s> {
    /// Locks the bodies of `manager`.
    pub fn new(manager: &'s BodyManager) -> Self {
        Self { manager }
    }

    /// Locks a body for reading. `None` when it does not exist.
    pub fn read(&self, id: BodyID) -> Option<BodyLockRead<'s>> {
        self.manager.lock_context().check("BodyLockInterface::read");
        let scope = self.manager.lock_context().lock(PerBody);
        let (slot, shard) = (self.manager.slot(id.get_index()), read(self.manager.shard(id.get_index())));
        find(&shard, slot, id)?;
        Some(BodyLockRead { manager: self.manager, id, shard, _scope: scope })
    }

    /// Locks a body for writing. `None` when it does not exist.
    pub fn write(&self, id: BodyID) -> Option<BodyLockWrite<'s>> {
        self.manager.lock_context().check("BodyLockInterface::write");
        let scope = self.manager.lock_context().lock(PerBody);
        let (slot, shard) = (self.manager.slot(id.get_index()), write(self.manager.shard(id.get_index())));
        find(&shard, slot, id)?;
        Some(BodyLockWrite { manager: self.manager, id, shard, _scope: scope })
    }

    /// Locks bodies for reading.
    pub fn read_multi(&self, ids: &[BodyID]) -> BodyLockMultiRead<'s> {
        self.manager.lock_context().check("BodyLockInterface::read_multi");
        let scope = self.manager.lock_context().lock(PerBody);
        let shards = self.manager.lock_shards(ids, read);
        BodyLockMultiRead { manager: self.manager, ids: ids.into(), shards, _scope: scope }
    }

    /// Locks bodies for writing.
    pub fn write_multi(&self, ids: &[BodyID]) -> BodyLockMultiWrite<'s> {
        self.manager.lock_context().check("BodyLockInterface::write_multi");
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
    /// By the number of the shard, `None` when it has none of the bodies.
    shards: Vec<Option<RwLockReadGuard<'s, Shard>>>,
    _scope: LockScope,
}

impl BodyLockMultiRead<'_> {
    /// The body with ID number `i`. `None` when it does not exist.
    pub fn body(&self, i: usize) -> Option<BodyRef<'_>> {
        let (id, index) = (self.ids[i], self.ids[i].get_index());
        let shard = self.shards[self.manager.shard_index(index)].as_ref()?;
        Some(BodyRef::new(index, self.manager.arrays(), find(shard, self.manager.slot(index), id)?))
    }
}

/// Bodies that are locked for writing.
pub struct BodyLockMultiWrite<'s> {
    manager: &'s BodyManager,
    ids: Vec<BodyID>,
    /// By the number of the shard, `None` when it has none of the bodies.
    shards: Vec<Option<RwLockWriteGuard<'s, Shard>>>,
    _scope: LockScope,
}

impl BodyLockMultiWrite<'_> {
    /// The body with ID number `i`. `None` when it does not exist.
    pub fn body(&mut self, i: usize) -> Option<BodyMut<'_>> {
        let (id, index) = (self.ids[i], self.ids[i].get_index());
        let shard = self.shards[self.manager.shard_index(index)].as_mut()?;
        Some(BodyMut::new(index, self.manager.arrays(), find_mut(shard, self.manager.slot(index), id)?))
    }

    /// The bodies that exist, for [`BodyManager::activate_bodies`].
    pub fn steps(&self) -> impl Iterator<Item = BodyStep<'_>> {
        self.ids.iter().filter_map(|&id| {
            let index = id.get_index();
            let shard = self.shards[self.manager.shard_index(index)].as_ref()?;
            let cold = find(shard, self.manager.slot(index), id)?;
            Some(BodyStep::new(BodyRef::new(index, self.manager.arrays(), cold)))
        })
    }

    /// Two bodies at the same time. `None` when one does not exist or when they are the same.
    pub fn two(&mut self, i: usize, j: usize) -> Option<[BodyMut<'_>; 2]> {
        let ids = [self.ids[i], self.ids[j]];
        let [a, b] = ids.map(|id| (self.manager.shard_index(id.get_index()), self.manager.slot(id.get_index())));
        let body = |id: BodyID, cold| BodyMut::new(id.get_index(), self.manager.arrays(), cold);
        if a.0 != b.0 {
            let [shard_a, shard_b] = self.shards.get_disjoint_mut([a.0, b.0]).ok()?;
            let cold_a = find_mut(shard_a.as_mut()?, a.1, ids[0])?;
            return Some([body(ids[0], cold_a), body(ids[1], find_mut(shard_b.as_mut()?, b.1, ids[1])?)]);
        }
        let [cold_a, cold_b] = self.shards[a.0].as_mut()?.get_disjoint_mut([a.1, b.1]).ok()?;
        let cold_a = cold_a.as_mut().filter(|cold| cold.id == ids[0])?;
        Some([body(ids[0], cold_a), body(ids[1], cold_b.as_mut().filter(|cold| cold.id == ids[1])?)])
    }
}
