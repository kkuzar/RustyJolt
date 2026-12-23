// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! A scene with height fields against the trace of C++, for each number of threads.

#[path = "common/scene.rs"]
#[allow(dead_code)] // Only the traces
mod scene;

use rustyjolt_testkit::Trace;

#[test]
fn height_field_terrain() {
    let golden = Trace::load("HeightFieldTerrain");
    for num_threads in [1, 2, 4, 8, 13] {
        if let Err(error) = golden.compare(&scene::trace("HeightFieldTerrain", num_threads, &golden)) {
            panic!("{num_threads} threads: {error}");
        }
    }
}
