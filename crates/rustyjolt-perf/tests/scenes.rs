// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The program against the hashes of `PerformanceTest`. A debug build runs fewer steps.
//!
//! `MaxBodies` has no test: it needs more than 8 GB.

use std::process::Command;

/// Runs a scene with 4 threads and compares its hash with that of C++, for single and double precision.
fn check(scene: &str, steps: u32, hashes: [&str; 2]) {
    let hash = hashes[usize::from(cfg!(feature = "double-precision"))];
    // As third_party/JoltPhysics/.github/workflows/determinism_check.yml
    let quality = if scene == "CharacterVirtual" { "Discrete" } else { "LinearCast" };
    let output = Command::new(env!("CARGO_BIN_EXE_rustyjolt-perf"))
        .args([&format!("-s={scene}"), "-t=4", &format!("-q={quality}")])
        .args([&format!("-i={steps}"), &format!("-validate_hash={hash}")])
        // The meshes of C++ are larger, see `scenes.rs`
        .env("RUSTYJOLT_LARGE_MESH_MAX_N", "500")
        .output()
        .unwrap();
    let text = String::from_utf8(output.stdout).unwrap();
    assert!(output.status.success() && text.contains(hash), "{text}");
}

/// The steps and hashes in a debug build, and in a release build.
fn check_scene(scene: &str, debug: (u32, [&str; 2]), release: [&str; 2]) {
    let (steps, hashes) = if cfg!(debug_assertions) { debug } else { (500, release) };
    check(scene, steps, hashes);
}

#[test]
fn convex_vs_mesh() {
    // 500 steps: third_party/JoltPhysics/.github/workflows/determinism_check.yml
    let release = ["0xa3c7ea66d984748b", "0xd086c94dd2ffcf9"];
    check_scene("ConvexVsMesh", (100, ["0x8de6b31052442bd0", "0xf51ef364a0b6a2e6"]), release);
}

#[test]
fn high_speed() {
    // 500 steps: third_party/JoltPhysics/.github/workflows/determinism_check.yml
    let release = ["0xa97041874c6cc529", "0x671dd307677948c0"];
    check_scene("HighSpeed", (20, ["0xdebbc53b2ef56dfa", "0x20801f5e4fe04152"]), release);
}

#[test]
fn convex_hull_pile() {
    let release = ["0x89409df9c3f44914", "0x8b51bdfa31c8b49a"];
    check_scene("ConvexHullPile", (30, ["0xd7f6e3a0b4c52f75", "0xff3988e8de46e345"]), release);
}

#[test]
fn large_mesh() {
    check_scene(
        "LargeMesh",
        (100, ["0x6728a5c51f4c9b11", "0xd6781dd1b92c2f90"]),
        ["0x2b6047f6e8d5bd1c", "0x73b042d266f019ef"],
    );
}

#[test]
fn ragdoll() {
    // 500 steps: third_party/JoltPhysics/.github/workflows/determinism_check.yml
    let release = ["0xc1238c2304dda19", "0x3567084826df4c15"];
    check_scene("Ragdoll", (30, ["0x505af9ef4effd198", "0x63696962bb2f1842"]), release);
}

#[test]
fn character_virtual() {
    // 500 steps: third_party/JoltPhysics/.github/workflows/determinism_check.yml
    let release = ["0xf32f89985ee2bd80", "0x29959eb211cb7e43"];
    check_scene("CharacterVirtual", (100, ["0xa866ae2d978246b6", "0x9a9013a299be26db"]), release);
}
