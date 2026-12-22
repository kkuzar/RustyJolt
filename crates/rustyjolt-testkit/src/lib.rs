// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Test helpers: reads the results that `oracle/` recorded from C++ Jolt, and the random generator of the C++ tests.

mod golden;
mod random;

pub use golden::{Golden, In, Out};
pub use random::Random;
