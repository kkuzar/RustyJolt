// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Tracks which C++ `TEST_CASE`s are ported.
//!
//! A C++ test is named `File::Case`. A Rust test claims it with the comment `// CPP: File::Case` directly above
//! `#[test]`. `tests/manifest.txt` holds the waived tests and the minimum number of ported ones.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};

struct Status {
    ported: BTreeMap<String, PathBuf>,
    waived: BTreeMap<String, String>,
    todo: Vec<String>,
    minimum: usize,
}

fn files(dir: &Path, extension: &str, out: &mut Vec<PathBuf>) -> Result<(), String> {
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

fn read(path: &Path) -> Result<String, String> {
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

/// The keys that the `// CPP:` comments of one Rust source claim.
fn rust_keys(source: &str) -> Result<Vec<String>, String> {
    let lines: Vec<&str> = source.lines().map(str::trim).collect();
    let mut keys = Vec::new();
    for (i, line) in lines.iter().enumerate() {
        if let Some(key) = line.strip_prefix("// CPP: ") {
            // Several C++ tests may map to one Rust test, so more comments may follow.
            let test = lines[i..].iter().find(|l| !l.starts_with("//"));
            if test != Some(&"#[test]") {
                return Err(format!("`{line}` is not directly above #[test]"));
            }
            keys.push(key.to_string());
        }
    }
    Ok(keys)
}

fn status() -> Result<Status, String> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).parent().ok_or("no workspace root")?;

    let mut paths = Vec::new();
    files(&root.join("legacy/UnitTests"), "cpp", &mut paths)?;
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

/// Fails when a claim is wrong or a ported test got lost.
pub fn check() -> Result<(), String> {
    let s = status()?;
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
    }

    #[test]
    fn every_cpp_test_is_accounted_for() {
        let s = status().unwrap();
        assert_eq!(s.ported.len() + s.waived.len() + s.todo.len(), 694);
        assert_eq!(s.waived.len(), 5);
    }
}
