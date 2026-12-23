// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The test cases of `Physics/SoftBodyTests.cpp` for the update. A target of its own, because `cpp/main.rs` belongs to all
//! packages.

#[path = "cpp/common.rs"]
mod common;
#[path = "cpp/soft_body_tests/s7.rs"]
mod s7;
#[path = "cpp/test_layers.rs"]
#[allow(dead_code)]
mod test_layers;

#[path = "."]
mod contact_listener_tests {
    #[path = "common/logging_contact_listener.rs"]
    #[allow(dead_code)]
    pub mod logging_contact_listener;
}

#[path = "."]
mod physics_step_listener_tests {
    #[path = "common/physics_test_context.rs"]
    pub mod physics_test_context;
}
