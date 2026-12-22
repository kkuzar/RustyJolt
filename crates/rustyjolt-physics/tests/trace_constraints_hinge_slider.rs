// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Scenes with hinges and sliders against the traces of C++, for each number of threads.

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
fn hinge_island() {
    check("HingeIsland");
}

#[test]
fn hinge_limits() {
    check("HingeLimits");
}

#[test]
fn hinge_motor() {
    check("HingeMotor");
}

#[test]
fn slider_limits() {
    check("SliderLimits");
}

#[test]
fn slider_motor() {
    check("SliderMotor");
}
