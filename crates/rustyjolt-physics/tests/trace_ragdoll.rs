// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Scenes with ragdolls against the traces of C++, for each number of threads.
#![cfg(not(feature = "object-layer-32"))]

#[path = "common/scene.rs"]
#[allow(dead_code)] // Only the traces
mod scene;

use rustyjolt_testkit::Trace;

fn check(name: &str) {
    let golden = Trace::load(name);
    for num_threads in [1, 2, 4, 8] {
        if let Err(error) = golden.compare(&scene::trace(name, num_threads, &golden)) {
            panic!("{name} with {num_threads} threads: {error}");
        }
    }
}

#[test]
fn ragdoll_add_remove() {
    check("RagdollAddRemove");
}

#[test]
fn ragdoll_motors() {
    check("RagdollMotors");
}

#[test]
fn ragdoll_pile() {
    check("RagdollPile");
}
