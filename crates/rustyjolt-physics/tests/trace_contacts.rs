// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Scenes with contacts against the traces of C++, for each number of threads.

#[path = "common/scene.rs"]
#[allow(dead_code)] // Only the traces
mod scene;

use rustyjolt_testkit::Trace;

fn check(name: &str) {
    // The large scene takes 20 s for each number of threads
    let all: &[usize] = if name == "Pyramid" { &[1, 8] } else { &[1, 2, 4, 8, 13] };
    let golden = Trace::load(name);
    for &num_threads in all {
        if let Err(error) = golden.compare(&scene::trace(name, num_threads)) {
            panic!("{name} with {num_threads} threads: {error}");
        }
    }
}

#[test]
fn add_remove() {
    check("AddRemove");
}

#[test]
fn body_limit() {
    check("BodyLimit");
}

#[test]
fn cache_limit() {
    check("CacheLimit");
}

#[test]
fn contact_limit() {
    check("ContactLimit");
}

#[test]
fn friction() {
    check("Friction");
}

#[test]
fn hello_world() {
    check("HelloWorld");
}

#[test]
fn kinematic() {
    check("Kinematic");
}

#[test]
fn large_island() {
    check("LargeIsland");
}

#[test]
fn locked_dofs() {
    check("LockedDofs");
}

#[test]
fn pair_queue_limit() {
    check("PairQueueLimit");
}

#[test]
fn pyramid() {
    check("Pyramid");
}

#[test]
fn resting() {
    check("Resting");
}

#[test]
fn restitution() {
    check("Restitution");
}

#[test]
fn sensor() {
    check("Sensor");
}

#[test]
fn sleep_wake() {
    check("SleepWake");
}

#[test]
fn stack() {
    check("Stack");
}

#[test]
fn zero_position_steps() {
    check("ZeroPositionSteps");
}
