// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// `tests/loom_query_locks.rs` includes this file

use rustyjolt_core::sync::{AtomicU32, Ordering::*, RwLock, RwLockReadGuard, thread};
use std::sync::{PoisonError, TryLockError};

/// `mQueryLocks` and `mQueryLockIdx` of C++. A query has the current lock for reading. Before the nodes of the old trees are
/// free, the update waits for the other locks.
///
/// C++ has 2 locks. But an update with several collision steps makes a new tree in each of them, and frees the old ones only
/// at the start of the next update. After two trees the first lock is the current one again, and nothing waits for a query
/// that has it since before the update. So here are more locks than new trees between two waits.
pub struct QueryLocks {
    locks: Box<[RwLock<()>]>,
    index: AtomicU32,
}

impl QueryLocks {
    /// `num_trees` is the maximum of calls of [`switch`](Self::switch) between two waits.
    pub fn new(num_trees: u32) -> Self {
        Self { locks: (0..=num_trees.max(1)).map(|_| RwLock::new(())).collect(), index: AtomicU32::new(0) }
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

    /// Call it when there is a new tree. Queries from now on use the next lock.
    pub fn switch(&self) {
        self.index.store((self.index.load(Relaxed) + 1) % self.locks.len() as u32, Release);
    }

    /// Waits for the queries before the last [`switch`](Self::switch). It need not keep the locks: a query that gets one of
    /// them later sees the new index.
    pub fn wait_for_old_queries(&self) {
        let current = self.index.load(Relaxed) as usize;
        for (_, lock) in self.locks.iter().enumerate().filter(|&(i, _)| i != current) {
            drop(lock.write().unwrap_or_else(PoisonError::into_inner));
        }
    }
}
