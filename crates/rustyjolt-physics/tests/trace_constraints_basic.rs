// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Scenes with point, fixed, distance and cone constraints against the traces of C++, for each number of threads.

#[path = "common/scene.rs"]
#[allow(dead_code)] // Only the traces
mod scene;

use rustyjolt_testkit::Trace;

fn check(name: &str) {
    let golden = Trace::load(name);
    for num_threads in [1, 2, 4, 8, 13] {
        if let Err(error) = golden.compare(&scene::trace(name, num_threads, &golden)) {
            panic!("{name} with {num_threads} threads: {error}");
        }
    }
}

#[test]
fn cone() {
    check("Cone");
}

#[test]
fn distance_spring() {
    check("DistanceSpring");
}

#[test]
fn fixed_beam() {
    check("FixedBeam");
}

#[test]
fn point_chain() {
    check("PointChain");
}

#[test]
fn simple_constraint_island() {
    check("SimpleConstraintIsland");
}
