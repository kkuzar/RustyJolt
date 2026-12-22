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

/// Two updates with some new trees each. The nodes of a tree are not free while a query uses it.
fn check(new_trees: u32) {
    let mut builder = loom::model::Builder::new();
    builder.preemption_bound = Some(3);
    builder.check(move || {
        // The number of the current tree and of the first one that is not free
        let world = Arc::new((QueryLocks::new(new_trees), AtomicU32::new(0), AtomicU32::new(0)));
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
        for update in 1..3 {
            for tree in (update - 1) * new_trees + 1..=update * new_trees {
                current.store(tree, Release);
                locks.switch();
            }
            locks.wait_for_old_queries();
            first.store(update * new_trees, Release);
        }
        query.join().unwrap();
    });
}

#[test]
fn updates_with_one_new_tree() {
    check(1);
}

/// As with two collision steps.
#[test]
fn updates_with_two_new_trees() {
    check(2);
}
