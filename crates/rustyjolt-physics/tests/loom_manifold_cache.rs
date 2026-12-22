// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Model check of `ManifoldCaches`: a reader looks at the step again after it has the lock. It does not check the memory
//! orderings, because the `RwLock` of loom also synchronises readers.
#![cfg(loom)]

use loom::{model::Builder, thread};
use rustyjolt_core::{Hash, sync::Arc};
use rustyjolt_physics::*;

/// A step in which bodies 1 and 2 touch.
fn step(caches: &ManifoldCaches) {
    let [a, b] = [1, 2].map(BodyID::new);
    let write = caches.write(caches.step());
    let mut allocator = write.get_contact_allocator();
    let key = SubShapeIDPair { body1_id: a, body2_id: b, ..Default::default() };
    let manifold = allocator.create_manifold(&key, key.get_hash(), &CachedManifold::default()).unwrap();
    let key = BodyPair { body_a: a, body_b: b };
    let pair = CachedBodyPair { first_cached_manifold: INVALID_MANIFOLD_HANDLE, ..Default::default() };
    let pair = allocator.create_body_pair(&key, key.get_hash(), &pair).unwrap();
    pair.set_first_cached_manifold(manifold.handle());
    drop(write);
    caches.finalize(1, 1, None);
}

/// The bodies touch in each step, so another thread must see that also when a step ends and clears the old cache.
#[test]
fn last_step_while_a_step_ends() {
    let mut builder = Builder::new();
    builder.preemption_bound = Some(3);
    builder.max_branches = 100_000;
    builder.check(|| {
        let caches = Arc::new(ManifoldCaches::new(4, 4));
        step(&caches);
        let thread = {
            let caches = caches.clone();
            thread::spawn(move || step(&caches))
        };
        assert!(caches.were_bodies_in_contact(BodyID::new(1), BodyID::new(2)));
        thread.join().unwrap();
    });
}
