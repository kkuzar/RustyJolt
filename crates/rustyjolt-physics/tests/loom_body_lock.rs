// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Model check of the locks of several bodies: no order of the IDs gives a deadlock. It does not model that a lock of std
//! can make a new reader wait for a waiting writer.
#![cfg(loom)]

use loom::{model::Builder, thread};
use rustyjolt_physics::*;
use std::sync::Arc;

#[test]
fn several_bodies_in_any_order() {
    let mut builder = Builder::new();
    builder.preemption_bound = Some(3);
    builder.max_branches = 100_000;
    builder.check(|| {
        let layers = Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1));
        // Two locks, one for each body
        let manager = Arc::new(BodyManager::new(2, 2, layers.clone()));
        let [a, b] = [(); 2].map(|()| {
            let mut settings = BodyCreationSettings::default();
            settings.set_shape(SphereShape::new(1.0, None).unwrap());
            settings.motion_type = EMotionType::Dynamic;
            manager.add_body(Body::new(&settings, &*layers).unwrap()).ok().unwrap()
        });
        let writer = {
            let manager = manager.clone();
            thread::spawn(move || {
                let lock = BodyLockInterface::new(&manager).write_multi(&[b, a]);
                drop(lock);
            })
        };
        let reader = {
            let manager = manager.clone();
            thread::spawn(move || {
                let lock = BodyLockInterface::new(&manager).read_multi(&[b, a]);
                assert!(lock.body(0).is_some() && lock.body(1).is_some());
            })
        };
        let mut lock = BodyLockInterface::new(&manager).write_multi(&[a, b]);
        assert!(lock.body(0).is_some() && lock.body(1).is_some());
        drop(lock);
        writer.join().unwrap();
        reader.join().unwrap();
    });
}
