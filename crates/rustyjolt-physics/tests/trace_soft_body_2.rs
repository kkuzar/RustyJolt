// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Scenes with soft bodies against the traces of C++, for each number of threads. More in `trace_soft_body.rs`.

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
fn soft_bend() {
    check("SoftBend");
}

#[test]
fn soft_lra() {
    check("SoftLra");
}

#[test]
fn soft_rods() {
    check("SoftRods");
}

#[test]
fn soft_skinned() {
    check("SoftSkinned");
}

#[test]
fn soft_skinned_nan() {
    check("SoftSkinnedNan");
}

#[test]
fn soft_kinematic() {
    check("SoftKinematic");
}

#[test]
fn soft_force() {
    check("SoftForce");
}

#[test]
fn soft_update_position() {
    check("SoftUpdatePosition");
}

#[test]
fn soft_vertex_radius() {
    check("SoftVertexRadius");
}

#[test]
fn soft_listener() {
    check("SoftListener");
}

#[test]
fn soft_sensor() {
    check("SoftSensor");
}
