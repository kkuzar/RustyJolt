// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What each C++ standard library does in its own way, as `oracle/samples/Portable.h` has it for the C++ samples.
//!
//! `default_random_engine` and `mt19937` are [`Random`], and `uniform_real_distribution` is [`Random::range`].

pub use rustyjolt_testkit::Random;

const LN_2: f64 = 0.693147180559945309417;

/// A number from `min` up to and with `max`. C++: `uniform_int_distribution`.
pub fn uniform_int(random: &mut Random, min: i32, max: i32) -> i32 {
    let count = max.wrapping_sub(min).wrapping_add(1) as u32;
    min.wrapping_add((random.bits() % count) as i32)
}

/// Changes the order of the elements. C++: `shuffle`.
pub fn shuffle<T>(elements: &mut [T], random: &mut Random) {
    for i in (1..elements.len()).rev() {
        elements.swap(i, random.bits() as usize % (i + 1));
    }
}

fn exp_f64(x: f64) -> f64 {
    let k = (x / LN_2 + 0.5).floor();
    let r = x - k * LN_2;
    let sum = (1..=16).rev().fold(1.0, |sum, i| 1.0 + sum * r / f64::from(i));
    sum * f64::from_bits(((k as i64 + 1023) as u64) << 52)
}

/// `e^x` for `|x| < 700`. C++: `exp`.
pub fn exp(x: f32) -> f32 {
    exp_f64(x.into()) as f32
}

/// `x^y` for `x > 0`. C++: `pow`.
pub fn pow(x: f32, y: f32) -> f32 {
    // x = m * 2^exponent, with m from 0.5 to 1
    let bits = f64::from(x).to_bits();
    let exponent = (bits >> 52) as i32 - 1022;
    let m = f64::from_bits((bits & ((1 << 52) - 1)) | (1022 << 52));
    let s = (m - 1.0) / (m + 1.0);
    let sum = (1..=41).rev().step_by(2).fold(0.0, |sum, i| sum * (s * s) + 1.0 / f64::from(i));
    exp_f64(f64::from(y) * (2.0 * s * sum + f64::from(exponent) * LN_2)) as f32
}
