// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Scenes with continuous collision detection against soft bodies, against the traces of C++.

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
fn soft_vs_fast() {
    check("SoftVsFast");
}

#[test]
fn soft_vs_fast_listener() {
    check("SoftVsFastListener");
}

#[test]
fn soft_vs_fast_scales() {
    check("SoftVsFastScales");
}

#[test]
fn soft_vs_fast_sum() {
    check("SoftVsFastSum");
}

#[test]
fn soft_vs_fast_clamp() {
    check("SoftVsFastClamp");
}

#[test]
fn soft_vs_fast_plane() {
    check("SoftVsFastPlane");
}

#[test]
fn soft_vs_fast_threshold() {
    check("SoftVsFastThreshold");
}
