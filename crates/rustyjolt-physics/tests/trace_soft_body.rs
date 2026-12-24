// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Scenes with soft bodies against the traces of C++, for each number of threads.

#[path = "common/scene.rs"]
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
fn soft_cube() {
    check("SoftCube");
}

#[test]
fn soft_friction() {
    check("SoftFriction");
}

#[test]
fn soft_restitution() {
    check("SoftRestitution");
}

#[test]
fn soft_gravity() {
    check("SoftGravity");
}

#[test]
fn soft_pressure() {
    check("SoftPressure");
}

#[test]
fn soft_shapes() {
    check("SoftShapes");
}

#[test]
fn soft_large_cloth() {
    check("SoftLargeCloth");
}

#[test]
fn soft_many() {
    check("SoftMany");
}

#[test]
fn soft_constraints() {
    check("SoftConstraints");
}

#[test]
fn soft_save_restore() {
    check("SoftSaveRestore");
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

#[test]
fn cloth() {
    check("Cloth");
}
