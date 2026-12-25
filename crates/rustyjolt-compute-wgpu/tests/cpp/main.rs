// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The C++ tests of `third_party/JoltPhysics/UnitTests` that need a GPU, and own tests.

#[path = "../../../rustyjolt-physics/tests/cpp/common.rs"]
mod common;
mod compute_tests;
mod errors;
mod hair_tests;
#[path = "../../../rustyjolt-physics/tests/common/physics_test_context.rs"]
mod physics_test_context;
#[allow(dead_code)]
#[path = "../../../rustyjolt-physics/tests/cpp/test_layers.rs"]
mod test_layers;

/// Where the files of `rustyjolt-physics` look for it.
mod physics_step_listener_tests {
    pub(crate) use crate::physics_test_context;
}
