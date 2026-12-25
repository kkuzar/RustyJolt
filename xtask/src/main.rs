// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Repository tasks: `cargo xtask <command>`.

mod ffi;
mod manifest;
mod wgsl;

use rustyjolt_testkit::Trace;
use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let args: Vec<&str> = args.iter().map(String::as_str).collect();
    let result = match args[..] {
        ["manifest", "--check"] => manifest::check(),
        ["manifest", "--todo"] => manifest::print_todo(),
        ["ffi"] => ffi::check(),
        ["wgsl"] => wgsl::make(false),
        ["wgsl", "--check"] => wgsl::make(true),
        ["diff", first, second] => diff(first, second),
        _ => Err(
            "usage: cargo xtask manifest --check | manifest --todo | ffi | wgsl [--check] | diff <first.jgt> <second.jgt>"
                .into(),
        ),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("{message}");
            ExitCode::FAILURE
        }
    }
}

/// Finds the first difference between two files of `jolt-oracle trace`.
fn diff(first: &str, second: &str) -> Result<(), String> {
    let read = |path: &str| Trace::parse(&std::fs::read(path).map_err(|e| format!("{path}: {e}"))?);
    println!("{} steps are equal", read(first)?.compare(&read(second)?)?);
    Ok(())
}
