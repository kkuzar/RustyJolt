// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use std::array::from_fn;
use std::fmt;
use std::ops::{Index, IndexMut};

/// A vector of 16 bytes. As the result of a comparison, a component is true when its highest bit is set.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C, align(16))]
pub struct BVec16([u8; 16]);

impl BVec16 {
    /// Creates a vector from its bytes.
    #[inline(always)]
    pub const fn new(v: [u8; 16]) -> Self {
        Self(v)
    }

    /// All zeros.
    #[inline(always)]
    pub const fn zero() -> Self {
        Self([0; 16])
    }

    /// All components are `v`.
    #[inline(always)]
    pub const fn replicate(v: u8) -> Self {
        Self([v; 16])
    }

    /// Loads the first 16 bytes of `v`.
    #[inline(always)]
    pub fn load_byte16(v: &[u8]) -> Self {
        let mut r = [0; 16];
        r.copy_from_slice(&v[..16]);
        Self(r)
    }

    /// Compares each component.
    #[inline(always)]
    pub fn equals(a: Self, b: Self) -> Self {
        Self(from_fn(|i| if a.0[i] == b.0[i] { 0xff } else { 0 }))
    }

    /// Bitwise or.
    #[inline(always)]
    pub fn or(a: Self, b: Self) -> Self {
        Self(from_fn(|i| a.0[i] | b.0[i]))
    }

    /// Bitwise xor.
    #[inline(always)]
    pub fn xor(a: Self, b: Self) -> Self {
        Self(from_fn(|i| a.0[i] ^ b.0[i]))
    }

    /// Bitwise and.
    #[inline(always)]
    pub fn and(a: Self, b: Self) -> Self {
        Self(from_fn(|i| a.0[i] & b.0[i]))
    }

    /// Bitwise not.
    #[inline(always)]
    pub fn not(a: Self) -> Self {
        Self(a.0.map(|v| !v))
    }

    /// Tests if any component is true.
    #[inline(always)]
    pub fn test_any_true(self) -> bool {
        self.get_trues() != 0
    }

    /// Tests if all components are true.
    #[inline(always)]
    pub fn test_all_true(self) -> bool {
        self.get_trues() == 0xffff
    }

    /// Bit `i` is set when component `i` is true.
    #[inline(always)]
    pub fn get_trues(self) -> u32 {
        (0..16).fold(0, |r, i| r | u32::from(self.0[i] >> 7) << i)
    }
}

impl Index<usize> for BVec16 {
    type Output = u8;

    #[inline(always)]
    fn index(&self, coordinate: usize) -> &u8 {
        &self.0[coordinate]
    }
}

impl IndexMut<usize> for BVec16 {
    #[inline(always)]
    fn index_mut(&mut self, coordinate: usize) -> &mut u8 {
        &mut self.0[coordinate]
    }
}

impl fmt::Display for BVec16 {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        write!(f, "{}", self.0.map(|v| v.to_string()).join(", "))
    }
}
