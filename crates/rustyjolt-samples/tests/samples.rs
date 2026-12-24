// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares each sample with C++, in its own process because some have global counters. Not the harness of Rust: that
//! cannot show which samples are not ported.
//!
//! `cargo test -p rustyjolt-samples --release --test samples -- StackTest` runs one sample. A part of a name runs all
//! samples that have it. It fails when there is none, or when one of them is not ported or has no golden file.

use rustyjolt_samples::{CATEGORIES, Entry, Port, check, find};
use std::process::{Command, ExitCode};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

/// At least so many samples have code, so that a merge that loses a port fails. Do not change it in a port, because two equal
/// changes merge without a conflict: only the coordinator raises it, after the merge.
const NUM_PORTED: usize = 142;
/// How many samples run at once.
const MAX_PROCESSES: usize = 4;

/// Runs a sample and says how it went. `Err` when it failed.
fn run(entry: &Entry) -> Result<String, String> {
    let text = match entry.port {
        Port::Missing | Port::NoGolden(..) => unreachable!("only samples with a golden file run"),
        Port::State(_, reason) => format!("state equal, drawing not compared: {reason}"),
        Port::Equal(_) => "equal".into(),
    };
    let output = Command::new(env!("CARGO_BIN_EXE_samples"))
        .args(["check", entry.class])
        .current_dir(env!("CARGO_TARGET_TMPDIR"))
        .output();
    let output = output.map_err(|e| e.to_string())?;
    if output.status.success() {
        let restore = check::restore_note(entry).map(|note| format!(", {note}")).unwrap_or_default();
        return Ok(format!("{text}{restore}, world picture not compared"));
    }
    Err(format!("{}: {}", output.status, String::from_utf8_lossy(&output.stderr).trim_end()))
}

/// The names of the golden files must be those of the samples that say that they have one.
fn check_files(entries: &[&Entry]) -> Result<(), String> {
    let folder = check::golden_folder();
    let files = std::fs::read_dir(&folder).map_err(|e| format!("{}: {e}", folder.display()))?;
    let files: Vec<_> = files.map(|file| file.unwrap().path()).collect();
    let has_golden = |entry: &&&Entry| !matches!(entry.port, Port::NoGolden(..));
    let expected: Vec<_> =
        entries.iter().filter(has_golden).map(|entry| folder.join(entry.class).with_extension("jsh")).collect();
    let missing = expected.iter().filter(|path| !files.contains(path));
    let unknown = files.iter().filter(|path| !expected.contains(path));
    match missing.chain(unknown).next() {
        None => Ok(()),
        Some(path) => Err(format!("{} is missing or has no sample", path.display())),
    }
}

fn main() -> ExitCode {
    let (options, filters): (Vec<String>, Vec<String>) =
        std::env::args().skip(1).partition(|argument| argument.starts_with('-'));
    let all: Vec<&Entry> = CATEGORIES.iter().flat_map(|category| category.samples).collect();
    // The full name of a sample does not select others with a longer name
    let matches = |entry: &Entry, filter: &String| match find(filter) {
        Some(named) => named.class == entry.class,
        None => entry.class.contains(filter),
    };
    let selected = |entry: &Entry| filters.is_empty() || filters.iter().any(|filter| matches(entry, filter));
    // As the harness of Rust, for `cargo xtask manifest`: the names of what would run, and none of it is ignored
    if options.iter().any(|option| option == "--list") {
        if !options.iter().any(|option| option == "--ignored") {
            let runs = |entry: &&&Entry| matches!(entry.port, Port::State(..) | Port::Equal(_)) && selected(entry);
            all.iter().filter(runs).for_each(|entry| println!("{}: test", entry.class));
        }
        return ExitCode::SUCCESS;
    }
    let mut failures = Vec::new();
    if let Err(error) = check_files(&all) {
        failures.push(error);
    }
    let ported = all.iter().filter(|entry| entry.create().is_some()).count();
    if ported < NUM_PORTED {
        failures.push(format!("only {ported} samples have code, but NUM_PORTED is {NUM_PORTED}"));
    }
    for filter in &filters {
        if !all.iter().any(|entry| entry.class.contains(filter)) {
            failures.push(format!("no sample has the name {filter}"));
        }
    }
    let (mut not_ported, mut no_golden, mut runs) = (0, 0, Vec::new());
    for entry in all.iter().filter(|entry| selected(entry)) {
        let text = match entry.port {
            Port::State(..) | Port::Equal(_) => {
                runs.push(entry);
                continue;
            }
            Port::Missing => {
                not_ported += 1;
                "not ported".into()
            }
            Port::NoGolden(_, reason) => {
                no_golden += 1;
                format!("not compared: {reason}")
            }
        };
        println!("sample {} ... {text}", entry.class);
        if !filters.is_empty() {
            failures.push(format!("{}: {text}", entry.class));
        }
    }

    let (failures, passed) = (Mutex::new(failures), AtomicUsize::new(0));
    let next = AtomicUsize::new(0);
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get().min(MAX_PROCESSES));
    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| {
                while let Some(entry) = runs.get(next.fetch_add(1, Ordering::Relaxed)) {
                    match run(entry) {
                        Ok(text) => {
                            passed.fetch_add(1, Ordering::Relaxed);
                            println!("sample {} ... {text}", entry.class);
                        }
                        Err(error) => {
                            println!("sample {} ... FAILED", entry.class);
                            failures.lock().unwrap().push(format!("{}: {error}", entry.class));
                        }
                    }
                }
            });
        }
    });

    let (failures, passed) = (failures.into_inner().unwrap(), passed.into_inner());
    failures.iter().for_each(|failure| println!("\n{failure}"));
    let word = if failures.is_empty() { "ok" } else { "FAILED" };
    println!(
        "\ntest result: {word}. {passed} passed (world picture not compared); {} failed; {not_ported} not ported; {no_golden} not compared\n",
        failures.len()
    );
    if failures.is_empty() { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}
