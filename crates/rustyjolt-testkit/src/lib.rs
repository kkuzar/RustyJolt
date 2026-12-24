// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Test helpers: reads the results that `oracle/` recorded from C++ Jolt, its scenes, and the random generator of the C++
//! tests.

mod damage;
mod golden;
mod random;
mod trace;

pub use damage::damaged;
pub use golden::{Canonical, Golden, In, Out, canonical_state};
pub use random::Random;
pub use trace::{Trace, scene};

/// The number of worker threads for a test. wasm32-wasip1 has no threads: a pool there has no workers, and the thread
/// that waits runs all jobs.
pub fn workers(n: usize) -> usize {
    if cfg!(target_family = "wasm") { 0 } else { n }
}
