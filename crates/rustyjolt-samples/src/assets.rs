// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The files of `third_party/JoltPhysics/Assets`. C++: `AssetStream`.

use std::io::{Error, Result};
use std::path::{Path, PathBuf};

/// The place of a file, for example `terrain1.bof`. It can be missing.
pub fn asset_path(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../third_party/JoltPhysics/Assets").join(name)
}

/// The bytes of a file. The error has its name.
pub fn read_asset(name: &str) -> Result<Vec<u8>> {
    std::fs::read(asset_path(name)).map_err(|e| Error::new(e.kind(), format!("Cannot open asset {name}: {e}")))
}
