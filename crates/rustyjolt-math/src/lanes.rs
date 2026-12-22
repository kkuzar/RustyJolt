// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Operations on four lanes for the few places where the compiler does not find the vector instructions itself. They
//! give the same bits as the functions of [`Vec4`] and [`UVec4`], which are faster in all other places.

use crate::{UVec4, Vec4};
use std::hint::black_box;

/// Returns `v`. When the code behind it reads single components, LLVM would calculate each component on its own. This stores
/// the vectors in memory, which prevents that.
#[inline(always)]
pub fn keep_vectors<T>(v: T) -> T {
    black_box(v)
}

/// [`Vec4::min`]
#[inline(always)]
pub fn min(a: Vec4, b: Vec4) -> Vec4 {
    Vec4::min(a, b)
}

/// [`Vec4::max`]
#[inline(always)]
pub fn max(a: Vec4, b: Vec4) -> Vec4 {
    Vec4::max(a, b)
}

/// [`Vec4::greater`]
#[inline(always)]
pub fn greater(a: Vec4, b: Vec4) -> UVec4 {
    Vec4::greater(a, b)
}

/// [`UVec4::or`]
#[inline(always)]
pub fn or(a: UVec4, b: UVec4) -> UVec4 {
    UVec4::or(a, b)
}

/// [`UVec4::to_float`]
#[inline(always)]
pub fn to_float(v: UVec4) -> Vec4 {
    v.to_float()
}

/// [`UVec4::get_trues`] for the result of a comparison: all bits of a component are equal.
#[inline(always)]
pub fn get_trues(v: UVec4) -> u32 {
    let v = keep_vectors(v).store_int4();
    let pair = |i: usize| u64::from(v[i]) | u64::from(v[i + 1]) << 32;
    let bits = (pair(0) & 0x2_0000_0001) | (pair(2) & 0x8_0000_0004);
    (bits | bits >> 32) as u32 & 15
}
