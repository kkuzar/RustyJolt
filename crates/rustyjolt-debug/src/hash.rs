// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The recorder into a hash, to compare what is drawn with C++.

use crate::DebugRendererRecorder;
use rustyjolt_core::{HASH_SEED, hash_bytes};

impl DebugRendererRecorder {
    /// [`take_bytes`](Self::take_bytes) as their hash: C++ `HashBytes` over the bytes since the last call.
    pub fn take_hash(&self) -> u64 {
        hash_bytes(&self.take_bytes(), HASH_SEED)
    }
}
