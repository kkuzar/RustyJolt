// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The C++ tests of `third_party/JoltPhysics/UnitTests/Core` and `ObjectStream` for this crate, with the same assertions and tolerances.

mod linear_curve_test;
mod object_stream_test;
#[path = "../common/test_serializable.rs"]
mod test_serializable;
