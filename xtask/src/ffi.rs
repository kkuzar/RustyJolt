// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Rules of the interface for other languages that the compiler does not check.

use crate::manifest::{files, read};
use std::path::Path;

pub fn check() -> Result<(), String> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).parent().ok_or("no workspace root")?;
    let mut paths = vec![root.join("xtask/Cargo.toml")];
    files(&root.join("crates"), "toml", &mut paths)?;
    for path in paths.iter().filter(|path| path.ends_with("Cargo.toml")) {
        let text = read(path)?;
        if !text.contains("[lints]\nworkspace = true") {
            return Err(format!("{}: without `[lints] workspace = true`, `unsafe` is allowed", path.display()));
        }
        if (text.contains("uniffi") || text.contains("rustyjolt-ffi")) && !path.ends_with("rustyjolt-ffi/Cargo.toml") {
            return Err(format!(
                "{}: only rustyjolt-ffi may use uniffi, and no crate may use rustyjolt-ffi",
                path.display()
            ));
        }
    }

    if !read(&root.join("crates/rustyjolt-ffi/Cargo.toml"))?.contains("[\"macro-scaffolding\"]") {
        return Err("rustyjolt-ffi: without the feature `macro-scaffolding` UniFFI exports nothing".into());
    }

    let mut paths = Vec::new();
    files(&root.join("crates/rustyjolt-ffi/src"), "rs", &mut paths)?;
    let mut num_functions = 0;
    for path in &paths {
        num_functions += check_exports(&read(path)?).map_err(|e| format!("{}: {e}", path.display()))?;
    }
    if num_functions == 0 {
        return Err("rustyjolt-ffi exports no function: does this check still find them?".into());
    }
    println!("{num_functions} functions for other languages return a `Result`");
    Ok(())
}

/// The number of exported functions. A block goes from an attribute with `export` to the first `}` at the start of a line.
fn check_exports(text: &str) -> Result<usize, String> {
    let mut num_functions = 0;
    let mut is_export = false;
    let mut at = 0;
    for line in text.split_inclusive('\n') {
        let code = line.trim();
        is_export = (is_export || code.starts_with("#[") && code.contains("export")) && !line.starts_with('}');
        let function = code.trim_start_matches("pub(crate) ").trim_start_matches("pub ").trim_start_matches("async ");
        if is_export && function.starts_with("fn ") {
            let signature = text[at..].split(['{', ';']).next().unwrap_or_default().trim();
            if !signature.contains("-> Result<") {
                return Err(format!("`{signature}` must return a `Result`"));
            }
            num_functions += 1;
        }
        at += line.len();
    }
    Ok(num_functions)
}

#[test]
fn finds_all_exports() {
    assert_eq!(
        check_exports("fn a() {}\n#[uniffi::export]\nimpl A {\n    pub fn a(\n    ) -> Result<()> {\n    }\n}\n"),
        Ok(1)
    );
    for bad in [
        "#[uniffi::export]\npub fn a() {\n}",
        "#[export]\nfn a() {}",
        "#[uniffi::export]\nimpl A {\n    pub(crate) fn a() {\n    }\n}",
        "#[uniffi::export(default(x = 1))]\npub async fn a(x: u8) -> u8 {\n}",
        "#[uniffi::export]\nimpl A {\n    pub fn a() -> Result<()> {\n    }\n\n    fn b(\n        x: u8,\n    ) -> u8 {\n    }\n}",
    ] {
        assert!(check_exports(bad).is_err(), "{bad}");
    }
}
