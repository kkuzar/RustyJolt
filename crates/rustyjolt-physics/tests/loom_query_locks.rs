// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Model check of the locks between the queries and the updates of the broad phase.
#![cfg(loom)]

#[path = "../src/broad_phase/query_locks.rs"]
mod query_locks;

use query_locks::QueryLocks;
use rustyjolt_core::sync::{Arc, AtomicU32, Ordering::*, thread};

/// Two updates with a new tree each. The nodes of a tree are not free while a query uses it.
#[test]
fn query_during_two_updates() {
    loom::model(|| {
        // The number of the current tree and of the first one that is not free
        let world = Arc::new((QueryLocks::new(), AtomicU32::new(0), AtomicU32::new(0)));
        let query = {
            let world = world.clone();
            thread::spawn(move || {
                let (locks, current, first) = &*world;
                let _lock = locks.read();
                let tree = current.load(Acquire);
                assert!(first.load(Acquire) <= tree, "a query uses a tree that is free");
                assert!(first.load(Acquire) <= tree, "a query uses a tree that is free");
            })
        };
        let (locks, current, first) = &*world;
        for tree in 1..3 {
            current.store(tree, Release);
            locks.switch();
            let _lock = locks.wait_for_old_queries();
            first.store(tree, Release);
        }
        query.join().unwrap();
    });
}
