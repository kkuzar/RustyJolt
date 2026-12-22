// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables, dead_code)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_core::sync::{RwLockReadGuard, RwLockWriteGuard};

/// Locks bodies, to use them outside of [`BodyInterface`]. A lock also blocks other bodies, so hold it for a short time
/// and take only one at once: use a multi lock for several bodies.
///
/// In a callback of a step use the context of the callback, because these functions panic there.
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
        todo!()
    }

    /// Locks a body for writing. `None` when it does not exist.
    pub fn write(&self, id: BodyID) -> Option<BodyLockWrite<'s>> {
        todo!()
    }

    /// Locks bodies for reading.
    pub fn read_multi(&self, ids: &[BodyID]) -> BodyLockMultiRead<'s> {
        todo!()
    }

    /// Locks bodies for writing.
    pub fn write_multi(&self, ids: &[BodyID]) -> BodyLockMultiWrite<'s> {
        todo!()
    }
}

/// A body that is locked for reading.
pub struct BodyLockRead<'s> {
    manager: &'s BodyManager,
    id: BodyID,
    shard: RwLockReadGuard<'s, Shard>,
}

impl BodyLockRead<'_> {
    /// The body.
    pub fn body(&self) -> BodyRef<'_> {
        todo!()
    }
}

/// A body that is locked for writing.
pub struct BodyLockWrite<'s> {
    manager: &'s BodyManager,
    id: BodyID,
    shard: RwLockWriteGuard<'s, Shard>,
}

impl BodyLockWrite<'_> {
    /// The body.
    pub fn body(&mut self) -> BodyMut<'_> {
        todo!()
    }
}

/// Bodies that are locked for reading.
pub struct BodyLockMultiRead<'s> {
    manager: &'s BodyManager,
    ids: Vec<BodyID>,
    /// By the number of the shard, `None` when it has none of the bodies.
    shards: Vec<Option<RwLockReadGuard<'s, Shard>>>,
}

impl BodyLockMultiRead<'_> {
    /// The body with ID number `i`. `None` when it does not exist.
    pub fn body(&self, i: usize) -> Option<BodyRef<'_>> {
        todo!()
    }
}

/// Bodies that are locked for writing.
pub struct BodyLockMultiWrite<'s> {
    manager: &'s BodyManager,
    ids: Vec<BodyID>,
    /// By the number of the shard, `None` when it has none of the bodies.
    shards: Vec<Option<RwLockWriteGuard<'s, Shard>>>,
}

impl BodyLockMultiWrite<'_> {
    /// The body with ID number `i`. `None` when it does not exist.
    pub fn body(&mut self, i: usize) -> Option<BodyMut<'_>> {
        todo!()
    }

    /// Two bodies at the same time. `None` when one does not exist or when they are the same.
    pub fn two(&mut self, i: usize, j: usize) -> Option<[BodyMut<'_>; 2]> {
        todo!()
    }
}
