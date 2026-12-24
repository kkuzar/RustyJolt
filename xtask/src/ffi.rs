// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Rules of the interface for other languages that the compiler does not check.

use std::path::{Path, PathBuf};

pub fn check() -> Result<(), String> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
    for folder in files(&root.join("crates"))?.into_iter().chain([root.join("xtask")]) {
        let path = folder.join("Cargo.toml");
        let Ok(text) = std::fs::read_to_string(&path) else { continue };
        if !text.contains("[lints]\nworkspace = true") {
            return Err(format!("{}: without `[lints] workspace = true`, `unsafe` is allowed", path.display()));
        }
        if text.contains("uniffi") && !folder.ends_with("rustyjolt-ffi") {
            return Err(format!("{}: only rustyjolt-ffi may use uniffi", path.display()));
        }
    }
    let mut num_functions = 0;
    for path in files(&root.join("crates/rustyjolt-ffi/src"))?.iter().filter(|p| p.is_file()) {
        let text = read(path)?;
        for block in text.split("#[uniffi::export").skip(1) {
            let block = block.split("\n}").next().unwrap_or_default();
            for function in block.split("\n    pub fn ").skip(1) {
                let signature = function.split(" {\n").next().unwrap_or_default();
                if !signature.contains("-> Result<") {
                    return Err(format!("{}: `{signature}` must return a `Result`", path.display()));
                }
                num_functions += 1;
            }
        }
    }
    println!("{num_functions} functions for other languages return a `Result`");
    Ok(())
}

fn read(path: &Path) -> Result<String, String> {
    std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))
}

fn files(folder: &Path) -> Result<Vec<PathBuf>, String> {
    let entries = std::fs::read_dir(folder).map_err(|e| format!("{}: {e}", folder.display()))?;
    Ok(entries.flatten().map(|entry| entry.path()).collect())
}
