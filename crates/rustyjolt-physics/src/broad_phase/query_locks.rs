// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// `tests/loom_query_locks.rs` includes this file

use rustyjolt_core::sync::{AtomicU32, Ordering::*, RwLock, RwLockReadGuard, RwLockWriteGuard, thread};
use std::sync::{PoisonError, TryLockError};

/// `mQueryLocks` and `mQueryLockIdx` of C++. A query has the current lock for reading. Before the nodes of an old tree are
/// free, the other lock waits for the queries that can use them.
pub struct QueryLocks {
    locks: [RwLock<()>; 2],
    index: AtomicU32,
}

impl QueryLocks {
    pub fn new() -> Self {
        Self { locks: [RwLock::new(()), RwLock::new(())], index: AtomicU32::new(0) }
    }

    /// For a query.
    pub fn read(&self) -> RwLockReadGuard<'_, ()> {
        loop {
            let i = self.index.load(Acquire);
            // It fails only when `wait_for_old_queries` wants the lock, and then there is a new index. To wait here would be
            // a deadlock for a query in a collector of a query.
            let lock = match self.locks[i as usize].try_read() {
                Ok(lock) => lock,
                Err(TryLockError::Poisoned(error)) => error.into_inner(),
                Err(TryLockError::WouldBlock) => {
                    thread::yield_now();
                    continue;
                }
            };
            // C++ does not look again. When a step ends between the load and the lock, it has the wrong lock.
            if self.index.load(Acquire) == i {
                return lock;
            }
        }
    }

    /// Call it when there is a new tree. Queries from now on use the other lock.
    pub fn switch(&self) {
        self.index.store(self.index.load(Relaxed) ^ 1, Release);
    }

    /// Waits for the queries before the last [`switch`](Self::switch).
    pub fn wait_for_old_queries(&self) -> RwLockWriteGuard<'_, ()> {
        let old = self.index.load(Relaxed) ^ 1;
        self.locks[old as usize].write().unwrap_or_else(PoisonError::into_inner)
    }
}
