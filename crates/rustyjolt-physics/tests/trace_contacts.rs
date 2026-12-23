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
    check_steps(name, usize::MAX);
}

fn check_steps(name: &str, max_steps: usize) {
    let mut golden = Trace::load(name);
    golden.truncate(max_steps);
    for num_threads in [1, 2, 4, 8, 13] {
        if let Err(error) = golden.compare(&scene::trace(name, num_threads, &golden)) {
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

/// Also the ratio of the warm start and the impulses for the listener.
#[test]
fn large_island_settings() {
    check("LargeIslandSettings");
}

#[test]
fn locked_dofs() {
    check("LockedDofs");
}

#[test]
fn motion_type() {
    check("MotionType");
}

#[test]
fn pair_queue_limit() {
    check("PairQueueLimit");
}

#[test]
fn pyramid() {
    // All boxes lie on each other after about 75 steps. The job `reference` of CI does all steps, in release.
    check_steps("Pyramid", if cfg!(debug_assertions) { 100 } else { usize::MAX });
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
