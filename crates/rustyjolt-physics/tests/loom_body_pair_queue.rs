// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The queue for pairs of bodies with loom: `RUSTFLAGS="--cfg loom" cargo test --profile loom --test 'loom*'`.

#![cfg(loom)]

use loom::{model::Builder, thread};
use rustyjolt_physics::{BodyID, BodyPair};
use std::sync::Arc;

#[path = "../src/physics_system"]
mod physics_system {
    pub mod body_pair_queue;

    pub mod step_world {
        #[derive(Default)]
        pub struct Padded(pub rustyjolt_core::sync::AtomicU32);
    }
}

use physics_system::body_pair_queue::BodyPairQueues;

fn pair(i: u32) -> BodyPair {
    BodyPair { body_a: BodyID::new(i), body_b: BodyID::new(100 + i) }
}

/// The queue has one place, so that the writer uses it again while the other thread reads it.
#[test]
fn each_pair_comes_out_once() {
    let mut builder = Builder::new();
    builder.preemption_bound = Some(4);
    builder.check(|| {
        let queues = Arc::new(BodyPairQueues::new(2, 2));
        assert!(queues.push(0, pair(0)));
        let reader = {
            let queues = queues.clone();
            thread::spawn(move || [(); 2].map(|()| queues.pop(&mut 1)))
        };
        let mut all = vec![queues.pop(&mut 0)];
        for i in 1..3 {
            if !queues.push(0, pair(i)) {
                all.push(Some(pair(i)));
            }
        }
        all.extend(reader.join().unwrap());
        while let Some(pair) = queues.pop(&mut 0) {
            all.push(Some(pair));
        }
        let mut found: Vec<_> = all.into_iter().flatten().map(BodyPair::get_u64).collect();
        assert_eq!(found.len(), 3);
        for i in 0..3 {
            let at = found.iter().position(|&p| p == pair(i).get_u64()).unwrap();
            found.swap_remove(at);
        }
        assert_eq!((queues.len(0), queues.len(1)), (0, 0));
    });
}
