// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `exp` and `pow` that give the same bits on every system. C++ uses the C library here, which differs between systems.

#![expect(unused_variables)]

/// e to the power `x`. Calculates in `f64` and rounds, so it differs by at most 1 ULP from the exact value.
pub fn exp(x: f32) -> f32 {
    todo!()
}

/// `x` to the power `y`, with the special cases of C. Calculates in `f64` and rounds, so it differs by at most 1 ULP from
/// the exact value.
pub fn pow(x: f32, y: f32) -> f32 {
    todo!()
}
