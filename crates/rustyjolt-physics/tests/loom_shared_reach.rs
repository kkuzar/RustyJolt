// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Model check of the sequence lock of `SharedReach`: a character writes while queries of others read.
#![cfg(loom)]

#[path = "../src/character/shared_reach.rs"]
mod shared_reach;

use loom::{model::Builder, thread};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{RVec3, Real, Vec3};
use shared_reach::SharedReach;
use std::sync::Arc;

/// A state in which each of the words differs from those of another `n`.
fn state(n: u8) -> (RVec3, AABox) {
    let v = f32::from(n);
    let p = Real::from(v);
    let bounds = AABox { min: Vec3::new(-v, -v - 0.5, -v - 0.25), max: Vec3::new(v, v + 0.5, v + 0.25) };
    (RVec3::new(p, p + 0.5, p + 0.25), bounds)
}

/// One reader is enough: readers do not change anything, so they do not see each other.
#[test]
fn a_read_against_two_writes() {
    let mut builder = Builder::new();
    builder.preemption_bound = Some(3);
    builder.max_branches = 100_000;
    builder.check(|| {
        let shared = Arc::new(SharedReach::new(state(1).0, &state(1).1));
        let reader = thread::spawn({
            let shared = shared.clone();
            move || {
                let read = shared.read();
                let during_a_write = read.1.min.get_x().is_nan();
                assert!(during_a_write || (1..=3).any(|n| read == state(n)), "a mix: {read:?}");
            }
        });
        shared.write(state(2).0, &state(2).1);
        shared.write(state(3).0, &state(3).1);
        reader.join().unwrap();
        assert_eq!(shared.read(), state(3));
    });
}
