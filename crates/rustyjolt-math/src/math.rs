// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `Math.h` and `FindRoot.h`. These functions of C++ exist in the standard library: `Sqrt` is `sqrt`,
//! `CountTrailingZeros` is `trailing_zeros`, `CountLeadingZeros` is `leading_zeros`, `CountBits` is `count_ones`,
//! `GetNextPowerOf2` is `next_power_of_two`, `IsPowerOf2` is `is_power_of_two`, `AlignUp` is `next_multiple_of`,
//! `IsAligned` is `is_multiple_of` and `BitCast` is `to_bits` or `from_bits`.

use std::ops::Mul;

/// The constant pi.
pub const JPH_PI: f32 = std::f32::consts::PI;

/// A large value that, when squared, is still much smaller than `f32::MAX`. C++ calls it `cLargeFloat`.
pub const LARGE_FLOAT: f32 = 1.0e15;

/// `_mm_min_ps`: returns `b` when the values are equal or one is NaN.
///
/// LLVM 22 (Rust 1.95) and older compile `if a < 0.0 { a } else { 0.0 }` to `fminnm` on arm64, which gives -0 for
/// `a` = -0. The extra comparison prevents this. LLVM 23 is correct.
#[inline(always)]
pub fn sse_min<T: PartialOrd>(a: T, b: T) -> T {
    if cfg!(target_arch = "aarch64") && a == b {
        b
    } else if a < b {
        a
    } else {
        b
    }
}

/// `_mm_max_ps`: returns `b` when the values are equal or one is NaN. See [`sse_min`] for the extra comparison.
#[inline(always)]
pub fn sse_max<T: PartialOrd>(a: T, b: T) -> T {
    if cfg!(target_arch = "aarch64") && a == b {
        b
    } else if a > b {
        a
    } else {
        b
    }
}

/// `std::min`: returns `a` when the values are equal or one is NaN.
#[inline(always)]
pub fn std_min<T: PartialOrd>(a: T, b: T) -> T {
    sse_min(b, a)
}

/// `std::max`: returns `a` when the values are equal or one is NaN.
#[inline(always)]
pub fn std_max<T: PartialOrd>(a: T, b: T) -> T {
    sse_max(b, a)
}

/// Converts degrees to radians.
#[inline(always)]
pub const fn degrees_to_radians(v: f32) -> f32 {
    v * (JPH_PI / 180.0)
}

/// Converts radians to degrees.
#[inline(always)]
pub const fn radians_to_degrees(v: f32) -> f32 {
    v * (180.0 / JPH_PI)
}

/// Converts an angle in radians to the range [-pi, pi]. The number of steps grows with `v`.
///
/// Above 2^27 (and for infinity) the result is 0: subtracting 2 pi does not change such a number, so the loop of C++
/// does not end. Such a value can come from damaged saved data.
#[inline(always)]
pub fn center_angle_around_zero(mut v: f32) -> f32 {
    if v.abs() > 134_217_728.0 {
        return 0.0;
    }
    while v < -JPH_PI {
        v += 2.0 * JPH_PI;
    }
    while v > JPH_PI {
        v -= 2.0 * JPH_PI;
    }
    debug_assert!((-JPH_PI..=JPH_PI).contains(&v));
    v
}

/// `a * b - c * d`. The deterministic mode of C++ does not use fused multiply-add here either.
#[inline(always)]
pub fn difference_of_products(a: f32, b: f32, c: f32, d: f32) -> f32 {
    a * b - c * d
}

/// Clamps `v` between `min` and `max`.
#[inline(always)]
pub fn clamp<T: PartialOrd>(v: T, min: T, max: T) -> T {
    std_min(std_max(v, min), max)
}

/// `v * v`
#[inline(always)]
pub fn square<T: Copy + Mul<Output = T>>(v: T) -> T {
    v * v
}

/// `v * v * v`
#[inline(always)]
pub fn cubed<T: Copy + Mul<Output = T>>(v: T) -> T {
    v * v * v
}

/// `a / sqrt(b)`. The approximation of C++ is not deterministic, so its deterministic mode is exact too.
#[inline(always)]
pub fn mul_rsqrt_approximate(a: f32, b: f32) -> f32 {
    debug_assert!(b >= f32::MIN_POSITIVE);
    a / b.sqrt()
}

/// -1 when `v` is negative, otherwise 1 (also for -0).
#[inline(always)]
pub fn sign(v: f32) -> f32 {
    if v < 0.0 { -1.0 } else { 1.0 }
}

/// Finds the roots of `a x^2 + b x + c = 0`. Returns the number of roots and the roots. One root is returned
/// twice; zeros are returned when there is none.
pub fn find_root(a: f32, b: f32, c: f32) -> (usize, f32, f32) {
    if a == 0.0 {
        return match (b == 0.0, c == 0.0) {
            // Every x is a solution
            (true, true) => (1, 0.0, 0.0),
            (true, false) => (0, 0.0, 0.0),
            _ => (1, -c / b, -c / b),
        };
    }

    // See Numerical Recipes in C, Chapter 5.6 Quadratic and Cubic Equations
    let det = difference_of_products(b, b, 4.0 * a, c);
    if det < 0.0 {
        return (0, 0.0, 0.0);
    }
    let q = (b + sign(b) * det.sqrt()) / -2.0;
    let x1 = q / a;
    if det == 0.0 || q == 0.0 { (1, x1, x1) } else { (2, x1, c / q) }
}

/// Run by `cargo kani -p rustyjolt-math`.
#[cfg(kani)]
mod proofs {
    use super::*;

    /// The assertion in the function is true for a few turns in both directions.
    #[kani::proof]
    #[kani::unwind(5)]
    fn center_angle() {
        let v: f32 = kani::any();
        kani::assume(v.abs() <= 7.0 * JPH_PI);
        let angle = center_angle_around_zero(v);
        assert!(v.abs() > JPH_PI || angle == v);
        kani::cover!(v < -6.0 * JPH_PI && angle < 0.0);
    }
}
