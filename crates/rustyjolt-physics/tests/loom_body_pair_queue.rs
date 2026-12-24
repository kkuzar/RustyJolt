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

use physics_system::body_pair_queue::{BodyPairQueues, JobNumbers};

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

/// As in a step with one place for a job: it ends while another thread, which saw more work, starts the next one. The new
/// job pushes into the same queue, so it must see where the last one stopped, or a pair is lost.
#[test]
fn a_new_job_continues_the_queue_of_the_last_one() {
    loom::model(|| {
        let shared = Arc::new((BodyPairQueues::new(1, 4), JobNumbers::default()));
        shared.1.set_first(1);
        let first = {
            let shared = shared.clone();
            thread::spawn(move || {
                let (queues, numbers) = &*shared;
                assert!(queues.push(0, pair(0)) && queues.push(0, pair(1)));
                let found: Vec<_> = std::iter::from_fn(|| queues.pop(&mut 0)).map(BodyPair::get_u64).collect();
                numbers.release(0);
                found
            })
        };
        let (queues, numbers) = &*shared;
        let second = numbers.claim(1).map(|job| {
            assert!(queues.push(job, pair(2)));
            std::iter::from_fn(|| queues.pop(&mut 0)).map(BodyPair::get_u64).collect::<Vec<_>>()
        });
        let mut found = first.join().unwrap();
        if let Some(second) = second {
            found.extend(second);
            assert_eq!(found.len(), 3, "a pair is lost");
            assert!((0..3).all(|i| found.contains(&pair(i).get_u64())));
            assert_eq!(numbers.count(), 1);
        } else {
            assert_eq!(found, [pair(0).get_u64(), pair(1).get_u64()]);
            assert_eq!(numbers.count(), 0);
        }
    });
}
