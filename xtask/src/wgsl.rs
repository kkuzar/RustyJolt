// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Makes the shaders of `rustyjolt-compute-wgpu` from the HLSL of Jolt. `slangc` must be in the `PATH`; ci.yml has the
//! version.

use crate::manifest::{files, read};
use std::path::Path;
use std::process::Command;

fn slangc(args: &[&str]) -> Result<String, String> {
    let output = Command::new("slangc").args(args).output().map_err(|e| format!("slangc: {e}"))?;
    let text = |bytes| String::from_utf8_lossy(bytes).into_owned();
    // The version comes on stderr
    if args == ["-v"] {
        return Ok((text(&output.stdout) + &text(&output.stderr)).trim().into());
    }
    if output.status.success() { Ok(text(&output.stdout)) } else { Err(text(&output.stderr)) }
}

/// Writes the files, or fails when one of them is not up to date.
pub fn make(check: bool) -> Result<(), String> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).parent().ok_or("no workspace root")?;
    let version = slangc(&["-v"])?;
    let mut paths = Vec::new();
    files(&root.join("third_party/JoltPhysics/Jolt/Shaders"), "hlsl", &mut paths)?;
    for path in paths {
        let name = path.file_stem().unwrap_or_default().to_string_lossy();
        // The options of `third_party/JoltPhysics/Jolt/Jolt.cmake`
        let options = "-entry main -stage compute -target wgsl -no-mangle -DJPH_SHADER_WGSL -warnings-as-errors all \
                       -warnings-disable 30081";
        let mut args: Vec<&str> = options.split_whitespace().collect();
        let source = path.to_string_lossy();
        args.push(&source);
        let wgsl = format!(
            "// Made by `cargo xtask wgsl` with slangc {version} from third_party/JoltPhysics/Jolt/Shaders/{name}.hlsl. Do not change it.\n\
             // Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)\n\
             // SPDX-FileCopyrightText: 2026 Jorrit Rouwe\n\
             // SPDX-License-Identifier: MIT\n{}",
            slangc(&args)?
        );
        let to = root.join(format!("crates/rustyjolt-compute-wgpu/shaders/{name}.wgsl"));
        if !check {
            std::fs::write(&to, wgsl).map_err(|e| format!("{}: {e}", to.display()))?;
        } else if read(&to)? != wgsl {
            return Err(format!("{} is not up to date: run `cargo xtask wgsl`", to.display()));
        }
    }
    Ok(())
}
