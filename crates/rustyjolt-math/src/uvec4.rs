// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::Vec4;
use std::array::from_fn;
use std::fmt;
use std::ops::{Add, AddAssign, Index, IndexMut, Mul, Sub, SubAssign};

/// 4 unsigned integers. As the result of a comparison, a component is true when its highest bit is set.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C, align(16))]
pub struct UVec4(pub(crate) [u32; 4]);

impl UVec4 {
    /// Creates a vector from its components.
    #[inline(always)]
    pub const fn new(x: u32, y: u32, z: u32, w: u32) -> Self {
        Self([x, y, z, w])
    }

    /// All bits of a component are set when `f` returns true for it.
    #[inline(always)]
    pub(crate) fn mask(f: impl Fn(usize) -> bool) -> Self {
        Self(from_fn(|i| if f(i) { !0 } else { 0 }))
    }

    /// All zeros.
    #[inline(always)]
    pub const fn zero() -> Self {
        Self([0, 0, 0, 0])
    }

    /// All components are `v`.
    #[inline(always)]
    pub const fn replicate(v: u32) -> Self {
        Self([v, v, v, v])
    }

    /// `v` in X, the rest zero.
    #[inline(always)]
    pub const fn load_int(v: u32) -> Self {
        Self([v, 0, 0, 0])
    }

    /// Loads 4 integers.
    #[inline(always)]
    pub const fn load_int4(v: &[u32; 4]) -> Self {
        Self(*v)
    }

    /// Loads the 4 integers that start `offsets * SCALE` bytes after the start of `base`. The byte offsets must be multiples of 4.
    #[inline(always)]
    pub fn gather_int4<const SCALE: usize>(base: &[u32], offsets: UVec4) -> Self {
        Self(offsets.0.map(|o| {
            debug_assert!((o as usize * SCALE).is_multiple_of(4));
            base[o as usize * SCALE / 4]
        }))
    }

    /// Minimum of each component.
    #[inline(always)]
    pub fn min(a: Self, b: Self) -> Self {
        Self(from_fn(|i| a.0[i].min(b.0[i])))
    }

    /// Maximum of each component.
    #[inline(always)]
    pub fn max(a: Self, b: Self) -> Self {
        Self(from_fn(|i| a.0[i].max(b.0[i])))
    }

    /// Compares each component.
    #[inline(always)]
    pub fn equals(a: Self, b: Self) -> Self {
        Self::mask(|i| a.0[i] == b.0[i])
    }

    /// Takes each component from `set` where `control` is true, else from `not_set`.
    #[inline(always)]
    pub fn select(not_set: Self, set: Self, control: Self) -> Self {
        Self(from_fn(|i| if control.0[i] >> 31 != 0 { set.0[i] } else { not_set.0[i] }))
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

    /// Moves the components of `index` where `value` is true to the front. The rest is filled with W of `index`:
    /// `value` = (true, false, true, false) and `index` = (1, 2, 3, 4) gives (1, 3, 4, 4).
    #[inline(always)]
    pub fn sort4_true(value: Self, index: Self) -> Self {
        // If z, y or x is false, shift the components behind it to the left
        let v = Self::select(index.swizzle::<0, 1, 3, 3>(), index, value.splat_z());
        let v = Self::select(v.swizzle::<0, 2, 3, 3>(), v, value.splat_y());
        Self::select(v.swizzle::<1, 2, 3, 3>(), v, value.splat_x())
    }

    /// The X component.
    #[inline(always)]
    pub const fn get_x(self) -> u32 {
        self.0[0]
    }

    /// The Y component.
    #[inline(always)]
    pub const fn get_y(self) -> u32 {
        self.0[1]
    }

    /// The Z component.
    #[inline(always)]
    pub const fn get_z(self) -> u32 {
        self.0[2]
    }

    /// The W component.
    #[inline(always)]
    pub const fn get_w(self) -> u32 {
        self.0[3]
    }

    /// Sets the X component.
    #[inline(always)]
    pub fn set_x(&mut self, x: u32) {
        self.0[0] = x;
    }

    /// Sets the Y component.
    #[inline(always)]
    pub fn set_y(&mut self, y: u32) {
        self.0[1] = y;
    }

    /// Sets the Z component.
    #[inline(always)]
    pub fn set_z(&mut self, z: u32) {
        self.0[2] = z;
    }

    /// Sets the W component.
    #[inline(always)]
    pub fn set_w(&mut self, w: u32) {
        self.0[3] = w;
    }

    /// Picks a component for each component.
    #[inline(always)]
    pub fn swizzle<const X: usize, const Y: usize, const Z: usize, const W: usize>(self) -> Self {
        const { assert!(X < 4 && Y < 4 && Z < 4 && W < 4) };
        Self([self.0[X], self.0[Y], self.0[Z], self.0[W]])
    }

    /// X in all components.
    #[inline(always)]
    pub fn splat_x(self) -> Self {
        Self([self.0[0], self.0[0], self.0[0], self.0[0]])
    }

    /// Y in all components.
    #[inline(always)]
    pub fn splat_y(self) -> Self {
        Self([self.0[1], self.0[1], self.0[1], self.0[1]])
    }

    /// Z in all components.
    #[inline(always)]
    pub fn splat_z(self) -> Self {
        Self([self.0[2], self.0[2], self.0[2], self.0[2]])
    }

    /// W in all components.
    #[inline(always)]
    pub fn splat_w(self) -> Self {
        Self([self.0[3], self.0[3], self.0[3], self.0[3]])
    }

    /// Converts each component to a float. Like `_mm_cvtepi32_ps`, it reads the component as a signed integer.
    #[inline(always)]
    pub fn to_float(self) -> Vec4 {
        Vec4(self.0.map(|v| v as i32 as f32))
    }

    /// The same bits as floats.
    #[inline(always)]
    pub fn reinterpret_as_float(self) -> Vec4 {
        Vec4(self.0.map(f32::from_bits))
    }

    /// The dot product in all components.
    #[inline(always)]
    pub fn dot_v(self, rhs: Self) -> Self {
        Self::replicate(self.dot(rhs))
    }

    /// The dot product.
    #[inline(always)]
    pub fn dot(self, rhs: Self) -> u32 {
        (self * rhs).0.into_iter().fold(0, u32::wrapping_add)
    }

    /// The components as an array. C++ calls it `StoreInt4`.
    #[inline(always)]
    pub const fn store_int4(self) -> [u32; 4] {
        self.0
    }

    /// Tests if any component is true.
    #[inline(always)]
    pub fn test_any_true(self) -> bool {
        self.get_trues() != 0
    }

    /// Tests if X, Y or Z is true.
    #[inline(always)]
    pub fn test_any_xyz_true(self) -> bool {
        self.get_trues() & 0b111 != 0
    }

    /// Tests if all components are true.
    #[inline(always)]
    pub fn test_all_true(self) -> bool {
        self.get_trues() == 0b1111
    }

    /// Tests if X, Y and Z are true.
    #[inline(always)]
    pub fn test_all_xyz_true(self) -> bool {
        self.get_trues() & 0b111 == 0b111
    }

    /// The number of components that are true.
    #[inline(always)]
    pub fn count_trues(self) -> u32 {
        self.get_trues().count_ones()
    }

    /// Bit 0 is set when X is true, bit 1 when Y is true, bit 2 when Z is true and bit 3 when W is true.
    #[inline(always)]
    pub fn get_trues(self) -> u32 {
        (self.0[0] >> 31) | (self.0[1] >> 31 << 1) | (self.0[2] >> 31 << 2) | (self.0[3] >> 31 << 3)
    }

    /// Shifts each component to the left.
    #[inline(always)]
    pub fn logical_shift_left<const COUNT: u32>(self) -> Self {
        const { assert!(COUNT < 32) };
        Self(self.0.map(|v| v << COUNT))
    }

    /// Shifts each component to the right and fills with zeros.
    #[inline(always)]
    pub fn logical_shift_right<const COUNT: u32>(self) -> Self {
        const { assert!(COUNT < 32) };
        Self(self.0.map(|v| v >> COUNT))
    }

    /// Shifts each component to the right and fills with the highest bit.
    #[inline(always)]
    pub fn arithmetic_shift_right<const COUNT: u32>(self) -> Self {
        const { assert!(COUNT < 32) };
        Self(self.0.map(|v| (v as i32 >> COUNT) as u32))
    }

    /// Expands the lower 4 16-bit values.
    #[inline(always)]
    pub fn expand4_uint16_lo(self) -> Self {
        let [x, y, _, _] = self.0;
        Self([x & 0xffff, x >> 16, y & 0xffff, y >> 16])
    }

    /// Expands the upper 4 16-bit values.
    #[inline(always)]
    pub fn expand4_uint16_hi(self) -> Self {
        let [_, _, z, w] = self.0;
        Self([z & 0xffff, z >> 16, w & 0xffff, w >> 16])
    }

    /// Expands bytes 0 to 3.
    #[inline(always)]
    pub fn expand4_byte0(self) -> Self {
        Self(self.0[0].to_le_bytes().map(u32::from))
    }

    /// Expands bytes 4 to 7.
    #[inline(always)]
    pub fn expand4_byte4(self) -> Self {
        Self(self.0[1].to_le_bytes().map(u32::from))
    }

    /// Expands bytes 8 to 11.
    #[inline(always)]
    pub fn expand4_byte8(self) -> Self {
        Self(self.0[2].to_le_bytes().map(u32::from))
    }

    /// Expands bytes 12 to 15.
    #[inline(always)]
    pub fn expand4_byte12(self) -> Self {
        Self(self.0[3].to_le_bytes().map(u32::from))
    }

    /// Shifts the components `4 - count` places to the left: 1 gives (W, 0, 0, 0) and 3 gives (Y, Z, W, 0).
    #[inline(always)]
    pub fn shift_components4_minus(self, count: usize) -> Self {
        debug_assert!(count <= 4);
        let mut padded = [0; 8];
        padded[..4].copy_from_slice(&self.0);
        let start = 4 - count;
        Self([padded[start], padded[start + 1], padded[start + 2], padded[start + 3]])
    }
}

/// Keeps the low 32 bits of each product.
impl Mul for UVec4 {
    type Output = Self;

    #[inline(always)]
    fn mul(self, rhs: Self) -> Self {
        Self(from_fn(|i| self.0[i].wrapping_mul(rhs.0[i])))
    }
}

impl Add for UVec4 {
    type Output = Self;

    #[inline(always)]
    fn add(self, rhs: Self) -> Self {
        Self(from_fn(|i| self.0[i].wrapping_add(rhs.0[i])))
    }
}

impl AddAssign for UVec4 {
    #[inline(always)]
    fn add_assign(&mut self, rhs: Self) {
        *self = *self + rhs;
    }
}

impl Sub for UVec4 {
    type Output = Self;

    #[inline(always)]
    fn sub(self, rhs: Self) -> Self {
        Self(from_fn(|i| self.0[i].wrapping_sub(rhs.0[i])))
    }
}

impl SubAssign for UVec4 {
    #[inline(always)]
    fn sub_assign(&mut self, rhs: Self) {
        *self = *self - rhs;
    }
}

impl Index<usize> for UVec4 {
    type Output = u32;

    #[inline(always)]
    fn index(&self, coordinate: usize) -> &u32 {
        &self.0[coordinate]
    }
}

impl IndexMut<usize> for UVec4 {
    #[inline(always)]
    fn index_mut(&mut self, coordinate: usize) -> &mut u32 {
        &mut self.0[coordinate]
    }
}

impl fmt::Display for UVec4 {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        let [x, y, z, w] = self.0;
        write!(f, "{x}, {y}, {z}, {w}")
    }
}
