// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The functions of the standard library are not equal on all platforms, so these must be used.

use crate::{JPH_PI, Vec4, std_min};

/// Sine of `x` in radians.
#[inline(always)]
pub fn sin(x: f32) -> f32 {
    Vec4::replicate(x).sin_cos().0.get_x()
}

/// Cosine of `x` in radians.
#[inline(always)]
pub fn cos(x: f32) -> f32 {
    Vec4::replicate(x).sin_cos().1.get_x()
}

/// Tangent of `x` in radians.
#[inline(always)]
pub fn tan(x: f32) -> f32 {
    Vec4::replicate(x).tan().get_x()
}

/// Arc sine, in the range [-pi / 2, pi / 2]. `x` is clamped to [-1, 1].
#[inline(always)]
pub fn asin(x: f32) -> f32 {
    Vec4::replicate(x).asin().get_x()
}

/// Arc cosine, in the range [0, pi]. `x` is clamped to [-1, 1].
#[inline(always)]
pub fn acos(x: f32) -> f32 {
    Vec4::replicate(x).acos().get_x()
}

/// An approximation of [`acos`] with a maximum error of 4.2e-3.
#[inline(always)]
pub fn acos_approximate(x: f32) -> f32 {
    // sqrt(1 - x) * (a + b x) with a = pi / 2 so that f(0) = pi / 2, and b fitted for the smallest error in [0, 1].
    // See: https://www.johndcook.com/blog/2022/09/06/inverse-cosine-near-1/
    let abs_x = std_min(x.abs(), 1.0);
    let val = (1.0 - abs_x).sqrt() * (JPH_PI / 2.0 - 0.175394 * abs_x);
    if x < 0.0 { JPH_PI - val } else { val }
}

/// Arc tangent, in the range [-pi / 2, pi / 2].
#[inline(always)]
pub fn atan(x: f32) -> f32 {
    Vec4::replicate(x).atan().get_x()
}

/// Arc tangent of `y / x` in the quadrant of (`x`, `y`), in the range [-pi, pi].
#[inline(always)]
pub fn atan2(y: f32, x: f32) -> f32 {
    Vec4::atan2(Vec4::replicate(y), Vec4::replicate(x)).get_x()
}
