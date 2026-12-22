// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Helpers for the few places where the compiler does not find the vector instructions itself. In all other places the
//! functions of [`Vec4`](crate::Vec4) and [`UVec4`] are faster.

use crate::UVec4;
use std::hint::black_box;

/// Returns `v`. When the code behind it reads single components, LLVM would calculate each component on its own. This stores
/// the vectors in memory, which prevents that.
#[inline(always)]
pub fn keep_vectors<T>(v: T) -> T {
    black_box(v)
}

/// [`UVec4::get_trues`] for the result of a comparison: all bits of a component are equal.
#[inline(always)]
pub fn get_trues(v: UVec4) -> u32 {
    let v = keep_vectors(v).store_int4();
    let pair = |i: usize| u64::from(v[i]) | u64::from(v[i + 1]) << 32;
    let bits = (pair(0) & 0x2_0000_0001) | (pair(2) & 0x8_0000_0004);
    (bits | bits >> 32) as u32 & 15
}
