// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The program against the hashes of `PerformanceTest -s=Pyramid`.

use std::process::Command;

fn run(steps: &str, hash: &str) -> (bool, String) {
    let args = ["-s=Pyramid", "-t=4", "-q=LinearCast", steps, &format!("-validate_hash={hash}")];
    let output = Command::new(env!("CARGO_BIN_EXE_rustyjolt-perf")).args(args).output().unwrap();
    (output.status.success(), String::from_utf8(output.stdout).unwrap())
}

#[test]
fn hash_is_that_of_cpp() {
    // The hashes after 500 steps are those of legacy/.github/workflows/determinism_check.yml
    let (steps, single, double) = if cfg!(debug_assertions) {
        ("-i=100", "0x438944063de06977", "0x927929cbe4377279")
    } else {
        ("-i=500", "0x393698641b478d29", "0x8bc7889888e7ad1b")
    };
    let hash = if cfg!(feature = "double-precision") { double } else { single };
    let (success, output) = run(steps, hash);
    assert!(success && output.contains(hash), "{output}");
}

#[test]
fn another_hash_fails() {
    let (success, output) = run("-i=1", "0x1");
    assert!(!success && output.contains("Fail hash validation"), "{output}");
}
