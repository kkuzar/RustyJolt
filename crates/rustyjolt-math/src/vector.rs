// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use std::fmt;
use std::ops::{Add, AddAssign, Div, DivAssign, Index, IndexMut, Mul, MulAssign, Neg, Sub, SubAssign};

/// A vector of `ROWS` floats.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vector<const ROWS: usize>(pub [f32; ROWS]);

impl<const ROWS: usize> Default for Vector<ROWS> {
    fn default() -> Self {
        Self::zero()
    }
}

impl<const ROWS: usize> Vector<ROWS> {
    /// The number of rows.
    #[inline(always)]
    pub const fn get_rows(&self) -> usize {
        ROWS
    }

    /// All zeros.
    #[inline(always)]
    pub const fn zero() -> Self {
        Self([0.0; ROWS])
    }

    /// Sets all components to zero.
    #[inline(always)]
    pub fn set_zero(&mut self) {
        *self = Self::zero();
    }

    /// Copies `num_rows` components of another vector.
    #[inline]
    pub fn copy_part<V: Index<usize, Output = f32>>(
        &mut self,
        v: &V,
        source_row: usize,
        num_rows: usize,
        dest_row: usize,
    ) {
        for r in 0..num_rows {
            self.0[dest_row + r] = v[source_row + r];
        }
    }

    /// Tests if all components are zero.
    #[inline]
    pub fn is_zero(&self) -> bool {
        self.0.iter().all(|&v| v == 0.0)
    }

    /// Tests if the squared length is at most `max_dist_sq`.
    #[inline]
    pub fn is_near_zero(&self, max_dist_sq: f32) -> bool {
        self.length_sq() <= max_dist_sq
    }

    /// Tests if the squared distance to `v` is at most `max_dist_sq`.
    #[inline]
    pub fn is_close(&self, v: Self, max_dist_sq: f32) -> bool {
        (v - *self).length_sq() <= max_dist_sq
    }

    /// The dot product.
    #[inline]
    pub fn dot(&self, v: Self) -> f32 {
        let mut dot = 0.0;
        for r in 0..ROWS {
            dot += self.0[r] * v.0[r];
        }
        dot
    }

    /// The squared length.
    #[inline]
    pub fn length_sq(&self) -> f32 {
        self.dot(*self)
    }

    /// The length.
    #[inline]
    pub fn length(&self) -> f32 {
        self.length_sq().sqrt()
    }

    /// Tests if the squared length is within `tolerance` of 1.
    #[inline]
    pub fn is_normalized(&self, tolerance: f32) -> bool {
        (self.length_sq() - 1.0).abs() <= tolerance
    }

    /// The vector divided by its length.
    #[inline]
    pub fn normalized(&self) -> Self {
        *self / self.length()
    }
}

impl<const ROWS: usize> Index<usize> for Vector<ROWS> {
    type Output = f32;

    #[inline(always)]
    fn index(&self, coordinate: usize) -> &f32 {
        &self.0[coordinate]
    }
}

impl<const ROWS: usize> IndexMut<usize> for Vector<ROWS> {
    #[inline(always)]
    fn index_mut(&mut self, coordinate: usize) -> &mut f32 {
        &mut self.0[coordinate]
    }
}

impl<const ROWS: usize> Mul<f32> for Vector<ROWS> {
    type Output = Self;

    #[inline]
    fn mul(self, v: f32) -> Self {
        Self(self.0.map(|x| x * v))
    }
}

impl<const ROWS: usize> Mul<Vector<ROWS>> for f32 {
    type Output = Vector<ROWS>;

    #[inline]
    fn mul(self, v: Vector<ROWS>) -> Vector<ROWS> {
        v * self
    }
}

impl<const ROWS: usize> MulAssign<f32> for Vector<ROWS> {
    #[inline]
    fn mul_assign(&mut self, v: f32) {
        *self = *self * v;
    }
}

impl<const ROWS: usize> Div<f32> for Vector<ROWS> {
    type Output = Self;

    #[inline]
    fn div(self, v: f32) -> Self {
        Self(self.0.map(|x| x / v))
    }
}

impl<const ROWS: usize> DivAssign<f32> for Vector<ROWS> {
    #[inline]
    fn div_assign(&mut self, v: f32) {
        *self = *self / v;
    }
}

impl<const ROWS: usize> Add for Vector<ROWS> {
    type Output = Self;

    #[inline]
    fn add(self, v: Self) -> Self {
        Self(std::array::from_fn(|r| self.0[r] + v.0[r]))
    }
}

impl<const ROWS: usize> AddAssign for Vector<ROWS> {
    #[inline]
    fn add_assign(&mut self, v: Self) {
        *self = *self + v;
    }
}

impl<const ROWS: usize> Neg for Vector<ROWS> {
    type Output = Self;

    #[inline]
    fn neg(self) -> Self {
        Self(self.0.map(|x| -x))
    }
}

impl<const ROWS: usize> Sub for Vector<ROWS> {
    type Output = Self;

    #[inline]
    fn sub(self, v: Self) -> Self {
        Self(std::array::from_fn(|r| self.0[r] - v.0[r]))
    }
}

impl<const ROWS: usize> SubAssign for Vector<ROWS> {
    #[inline]
    fn sub_assign(&mut self, v: Self) {
        *self = *self - v;
    }
}

impl<const ROWS: usize> fmt::Display for Vector<ROWS> {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        write!(f, "[{}]", self.0.map(|v| v.to_string()).join(", "))
    }
}
