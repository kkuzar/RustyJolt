// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Runs samples without a window: `samples` without arguments shows how.

use rustyjolt_samples::{CATEGORIES, Port, check, find};
use rustyjolt_testkit::Trace;
use std::process::ExitCode;

const USAGE: &str = "samples list
samples check <class>
samples dump <class> <frames> <threads> <state.jgt> [<drawing.jor> [world]]

`check` compares a sample with C++. `dump` writes what `jolt-samples dump` writes, for `cargo xtask diff`.";

fn list() {
    for category in CATEGORIES {
        println!("{}", category.name);
        for entry in category.samples {
            let port = match entry.port {
                Port::Missing => "not ported".into(),
                Port::State(_, reason) => format!("state equal, drawing not compared: {reason}"),
                Port::Equal(_) => "equal".into(),
                Port::NoGolden(_, reason) => format!("no golden file: {reason}"),
            };
            println!("    {:36} {port}", entry.class);
        }
    }
}

fn dump(
    class: &str,
    frames: &str,
    threads: &str,
    state_path: &str,
    drawing_path: Option<&str>,
    world: bool,
) -> Result<(), String> {
    let number = |text: &str| text.parse::<u16>().map_err(|e| format!("{text}: {e}"));
    let create = find(class).ok_or("unknown sample")?.create().ok_or("not ported")?;
    let (mut states, mut drawings) = (Trace::default(), Vec::new());
    check::run(create, number(frames)?.into(), number(threads)?.into(), world, |_, state, drawing| {
        states.push(state);
        if drawing_path.is_some() {
            drawings.extend_from_slice(drawing);
        }
        Ok(())
    })?;
    let write = |path: &str, bytes: &[u8]| std::fs::write(path, bytes).map_err(|e| format!("{path}: {e}"));
    write(state_path, &states.to_bytes())?;
    drawing_path.map_or(Ok(()), |path| write(path, &drawings))
}

fn main() -> ExitCode {
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let arguments: Vec<&str> = arguments.iter().map(String::as_str).collect();
    // It loads what `SimpleTest` leaves
    let snapshot = match arguments[..] {
        ["check" | "dump", "LoadSnapshotTest", ..] => check::write_snapshot(),
        _ => Ok(()),
    };
    let result = snapshot.and_then(|()| match arguments[..] {
        ["list"] => {
            list();
            Ok(())
        }
        ["check", class] => find(class).ok_or("unknown sample".into()).and_then(check::check),
        ["dump", class, frames, threads, state] => dump(class, frames, threads, state, None, false),
        ["dump", class, frames, threads, state, drawing] => dump(class, frames, threads, state, Some(drawing), false),
        ["dump", class, frames, threads, state, drawing, "world"] => {
            dump(class, frames, threads, state, Some(drawing), true)
        }
        _ => Err(USAGE.into()),
    });
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}
