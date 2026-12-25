// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Tracks which C++ `TEST_CASE`s are ported.
//!
//! A C++ test is named `File::Case`. A Rust test claims it with the comment `// CPP: File::Case` directly above
//! `#[test]`. `tests/manifest.txt` holds the waived tests and the number of ported ones.
//! A claim counts only when `cargo test` really runs the test.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

struct Status {
    ported: BTreeMap<String, PathBuf>,
    waived: BTreeMap<String, String>,
    todo: Vec<String>,
    minimum: usize,
}

pub fn files(dir: &Path, extension: &str, out: &mut Vec<PathBuf>) -> Result<(), String> {
    for entry in fs::read_dir(dir).map_err(|e| format!("{}: {e}", dir.display()))? {
        let path = entry.map_err(|e| e.to_string())?.path();
        if path.is_dir() {
            files(&path, extension, out)?;
        } else if path.extension().is_some_and(|e| e == extension) {
            out.push(path);
        }
    }
    Ok(())
}

pub fn read(path: &Path) -> Result<String, String> {
    fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))
}

/// The keys of all `TEST_CASE`s in one C++ source.
fn cpp_keys(stem: &str, source: &str) -> Vec<String> {
    source
        .lines()
        .filter_map(|line| line.trim_start().strip_prefix("TEST_CASE(\"")?.split('"').next())
        .map(|case| format!("{stem}::{case}"))
        .collect()
}

/// A file that only exists for the model checker: its tests do not run with a normal `cargo test`.
fn is_loom(source: &str) -> bool {
    source.lines().find(|l| !l.is_empty() && !l.starts_with("//")) == Some("#![cfg(loom)]")
}

/// CI runs only these files with loom, so a loom file in another place would never run.
fn check_loom_path(path: &Path) -> Result<(), String> {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    let folders = ["crates/rustyjolt-compute/tests", "crates/rustyjolt-core/tests", "crates/rustyjolt-physics/tests"];
    if folders.iter().any(|f| path.parent() == Some(Path::new(f))) && name.starts_with("loom") {
        return Ok(());
    }
    Err(format!(
        "{}: only tests/loom*.rs of rustyjolt-compute, -core and -physics may have #![cfg(loom)]",
        path.display()
    ))
}

/// The keys that the `// CPP:` comments of one Rust source claim.
fn rust_keys(source: &str) -> Result<Vec<String>, String> {
    let lines: Vec<&str> = source.lines().map(str::trim).collect();
    let mut keys = Vec::new();
    for (i, line) in lines.iter().enumerate() {
        if let Some(key) = line.strip_prefix("// CPP: ") {
            if is_loom(source) {
                return Err(format!("`{line}` is in a loom file, which a normal `cargo test` does not run"));
            }
            // Several C++ tests may map to one Rust test, so more comments may follow.
            let mut code = lines[i..].iter().filter(|l| !l.starts_with("//"));
            if code.next() != Some(&"#[test]") || !code.next().is_some_and(|l| l.starts_with("fn ")) {
                return Err(format!("`{line}` is not directly above #[test] and fn"));
            }
            keys.push(key.to_string());
        }
    }
    Ok(keys)
}

fn status() -> Result<Status, String> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).parent().ok_or("no workspace root")?;

    let mut paths = Vec::new();
    files(&root.join("third_party/JoltPhysics/UnitTests"), "cpp", &mut paths)?;
    let mut cpp = BTreeSet::new();
    for path in paths {
        let stem = path.file_stem().unwrap_or_default().to_string_lossy();
        for key in cpp_keys(&stem, &read(&path)?) {
            // One C++ file has two tests with the same name: the later one gets the suffix `#2`.
            let key = if cpp.contains(&key) { format!("{key}#2") } else { key };
            if !cpp.insert(key.clone()) {
                return Err(format!("duplicate C++ test {key}"));
            }
        }
    }

    let mut paths = Vec::new();
    files(&root.join("crates"), "rs", &mut paths)?;
    let mut ported = BTreeMap::new();
    for path in paths {
        for key in rust_keys(&read(&path)?).map_err(|e| format!("{}: {e}", path.display()))? {
            if !cpp.contains(&key) {
                return Err(format!("{}: no C++ test {key}", path.display()));
            }
            if let Some(first) = ported.insert(key.clone(), path.clone()) {
                return Err(format!("{key} is claimed in {} and {}", first.display(), path.display()));
            }
        }
    }

    let mut waived = BTreeMap::new();
    let mut minimum = 0;
    for line in read(&root.join("tests/manifest.txt"))?.lines().filter(|l| !l.is_empty() && !l.starts_with('#')) {
        if let Some(n) = line.strip_prefix("ported = ") {
            minimum = n.parse().map_err(|e| format!("{line}: {e}"))?;
            continue;
        }
        let (key, reason) = line.strip_prefix("waived ").and_then(|l| l.split_once(": ")).ok_or(line)?;
        if !cpp.contains(key) || ported.contains_key(key) {
            return Err(format!("{key} is waived but does not exist in C++ or is ported"));
        }
        waived.insert(key.to_string(), reason.to_string());
    }

    let todo = cpp.into_iter().filter(|k| !ported.contains_key(k) && !waived.contains_key(k)).collect();
    Ok(Status { ported, waived, todo, minimum })
}

/// The function names of the tests that `cargo test` lists.
fn listed(cargo_args: &[&str], filter: &[&str]) -> Result<Vec<String>, String> {
    let mut command = Command::new(env!("CARGO"));
    command.args(["test", "--workspace", "--all-targets", "-q"]).args(cargo_args).args(["--", "--list"]).args(filter);
    let output = command.output().map_err(|e| e.to_string())?;
    if !output.status.success() {
        return Err(String::from_utf8_lossy(&output.stderr).into());
    }
    let text = String::from_utf8_lossy(&output.stdout).into_owned();
    Ok(text.lines().filter_map(|l| l.strip_suffix(": test")?.rsplit("::").next().map(str::to_string)).collect())
}

/// Every `#[test]` in the sources must run, in both precisions. Those of the profiler need `profile`: the job
/// `golden-avx` runs them.
fn check_all_run(sources: &str) -> Result<(), String> {
    for cargo_args in [["--features", "profile"], ["--features", "double-precision,profile"]] {
        let ignored = listed(&cargo_args, &["--ignored"])?;
        if !ignored.is_empty() {
            return Err(format!("ignored tests are not allowed: {ignored:?}"));
        }
        let mut running = listed(&cargo_args, &[])?;
        for test in sources.split("#[test]\n").skip(1) {
            let name = test.split_once("fn ").and_then(|(_, f)| f.split('(').next()).unwrap_or_default();
            let at = running.iter().position(|r| r == name);
            running.swap_remove(at.ok_or_else(|| format!("`cargo test` {cargo_args:?} does not run {name}"))?);
        }
    }
    Ok(())
}

/// Every recorded result file must be read by a Rust test.
fn check_goldens(root: &Path, sources: &str) -> Result<(), String> {
    let mut goldens = Vec::new();
    if root.join("golden").exists() {
        files(&root.join("golden"), "jgv", &mut goldens)?;
    }
    for golden in goldens {
        let module = golden.file_stem().unwrap_or_default().to_string_lossy();
        if !sources.contains(&format!("Golden::load(\"{module}\")")) {
            return Err(format!("no Rust test loads {}", golden.display()));
        }
    }
    Ok(())
}

/// Fails when a claim is wrong, a ported test got lost or does not run, or a golden file is not used.
pub fn check() -> Result<(), String> {
    let s = status()?;
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).parent().ok_or("no workspace root")?;
    let mut paths = Vec::new();
    files(&root.join("crates"), "rs", &mut paths)?;
    let mut sources = String::new();
    for path in paths {
        let source = read(&path)?;
        if is_loom(&source) {
            check_loom_path(path.strip_prefix(root).unwrap_or(&path))?;
        } else {
            sources += &source;
        }
    }
    check_goldens(root, &sources)?;
    check_all_run(&sources)?;
    println!("{} ported, {} waived, {} to do", s.ported.len(), s.waived.len(), s.todo.len());
    if s.ported.len() != s.minimum {
        return Err(format!("tests/manifest.txt says `ported = {}`; set it to {}", s.minimum, s.ported.len()));
    }
    Ok(())
}

/// Prints the C++ tests that nobody ported yet.
pub fn print_todo() -> Result<(), String> {
    for key in status()?.todo {
        println!("{key}");
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_cpp_tests() {
        let source = "TEST_SUITE(\"S\")\n{\n\tTEST_CASE(\"TestA\")\n\t// TEST_CASE(\"No\")\n\tTEST_CASE(\"TestB\")";
        assert_eq!(cpp_keys("F", source), ["F::TestA", "F::TestB"]);
    }

    #[test]
    fn a_claim_must_be_above_a_test() {
        assert_eq!(rust_keys("  // CPP: F::A\n  // CPP: F::B\n  #[test]\n  fn a() {}").unwrap(), ["F::A", "F::B"]);
        assert!(rust_keys("// CPP: F::A\nfn a() {}").is_err());
        assert!(rust_keys("// CPP: F::A\n#[test]\n#[ignore]\nfn a() {}").is_err());
    }

    #[test]
    fn a_loom_file_has_no_claims() {
        assert!(is_loom("// License\n\n//! Doc\n#![cfg(loom)]\nuse a;"));
        assert!(!is_loom("// License\nuse a;\n#![cfg(loom)]"));
        assert!(rust_keys("//! Doc\n#![cfg(loom)]\n#[test]\nfn a() {}").unwrap().is_empty());
        assert!(rust_keys("#![cfg(loom)]\n// CPP: F::A\n#[test]\nfn a() {}").is_err());
    }

    #[test]
    fn a_loom_file_must_be_where_ci_runs_it() {
        let ok = |path| check_loom_path(Path::new(path)).is_ok();
        assert!(ok("crates/rustyjolt-core/tests/loom.rs") && ok("crates/rustyjolt-core/tests/loom_jobs.rs"));
        assert!(ok("crates/rustyjolt-physics/tests/loom.rs"));
        assert!(!ok("crates/rustyjolt-core/tests/stress.rs") && !ok("crates/rustyjolt-core/tests/cpp/loom.rs"));
        assert!(!ok("crates/rustyjolt-math/tests/loom.rs") && !ok("crates/rustyjolt-core/src/loom.rs"));
    }

    #[test]
    fn every_cpp_test_is_accounted_for() {
        let s = status().unwrap();
        assert_eq!(s.ported.len() + s.waived.len() + s.todo.len(), 694);
        assert_eq!(s.waived.len(), 5);
    }
}
