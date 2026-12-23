// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Scenes with `CharacterVirtual` against the traces of C++, with the state of the characters and all their callbacks.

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
fn cv_slopes() {
    check("CvSlopes");
}

#[test]
fn cv_stairs() {
    check("CvStairs");
}

#[test]
fn cv_platform() {
    check("CvPlatform");
}

#[test]
fn cv_crowd() {
    check("CvCrowd");
}

#[test]
fn compound() {
    check("CvCompound");
}
