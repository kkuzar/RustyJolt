// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The golden traces of the scenes with cars, with any number of threads.

#[path = "common/scene.rs"]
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
fn car_drive() {
    check("CarDrive");
}

#[test]
fn car_clutch() {
    check("CarClutch");
}

#[test]
fn car_differentials() {
    check("CarDifferentials");
}

#[test]
fn car_two() {
    check("CarTwo");
}

#[test]
fn cars() {
    check("Cars");
}
