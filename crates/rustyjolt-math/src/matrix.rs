// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `Matrix.h` and `DynMatrix.h`.

use crate::{Vector, difference_of_products, gaussian_elimination};
use std::fmt;
use std::ops::{Add, Index, IndexMut, Mul, Sub};

/// A matrix whose size and elements `m[(row, column)]` can be read and written, for `gaussian_elimination`.
pub trait AnyMatrix: IndexMut<(usize, usize), Output = f32> {
    /// The number of rows.
    fn get_rows(&self) -> usize;
    /// The number of columns.
    fn get_cols(&self) -> usize;
}

/// A matrix of `ROWS` x `COLS` floats, stored as columns.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Matrix<const ROWS: usize, const COLS: usize>(pub [Vector<ROWS>; COLS]);

impl<const ROWS: usize, const COLS: usize> Default for Matrix<ROWS, COLS> {
    fn default() -> Self {
        Self::zero()
    }
}

impl<const ROWS: usize, const COLS: usize> Matrix<ROWS, COLS> {
    /// All zeros.
    #[inline(always)]
    pub const fn zero() -> Self {
        Self([Vector::zero(); COLS])
    }

    /// Sets all elements to zero.
    #[inline(always)]
    pub fn set_zero(&mut self) {
        *self = Self::zero();
    }

    /// Tests if all elements are zero.
    #[inline]
    pub fn is_zero(&self) -> bool {
        self.0.iter().all(Vector::is_zero)
    }

    /// Ones on the diagonal, the rest zero.
    #[inline]
    pub fn identity() -> Self {
        let mut m = Self::zero();
        m.set_identity();
        m
    }

    /// Makes this an identity matrix.
    #[inline]
    pub fn set_identity(&mut self) {
        self.set_zero();
        for rc in 0..ROWS.min(COLS) {
            self.0[rc].0[rc] = 1.0;
        }
    }

    /// Tests if this is the identity matrix.
    #[inline]
    pub fn is_identity(&self) -> bool {
        *self == Self::identity()
    }

    /// A matrix with `v` on the diagonal. `D` is the smaller of `ROWS` and `COLS`.
    #[inline]
    pub fn diagonal<const D: usize>(v: &Vector<D>) -> Self {
        let mut m = Self::zero();
        m.set_diagonal(v);
        m
    }

    /// Makes this a matrix with `v` on the diagonal.
    #[inline]
    pub fn set_diagonal<const D: usize>(&mut self, v: &Vector<D>) {
        const { assert!(D == if ROWS < COLS { ROWS } else { COLS }) };
        self.set_zero();
        for rc in 0..D {
            self.0[rc].0[rc] = v.0[rc];
        }
    }

    /// Copies a part of another matrix into this one.
    #[inline]
    pub fn copy_part<M: Index<(usize, usize), Output = f32>>(
        &mut self,
        m: &M,
        source_row: usize,
        source_col: usize,
        num_rows: usize,
        num_cols: usize,
        dest_row: usize,
        dest_col: usize,
    ) {
        for c in 0..num_cols {
            for r in 0..num_rows {
                self.0[dest_col + c].0[dest_row + r] = m[(source_row + r, source_col + c)];
            }
        }
    }

    /// The transposed matrix.
    #[inline]
    pub fn transposed(&self) -> Matrix<COLS, ROWS> {
        let mut m = Matrix::<COLS, ROWS>::zero();
        for r in 0..ROWS {
            for c in 0..COLS {
                m.0[r].0[c] = self.0[c].0[r];
            }
        }
        m
    }

    /// Sets this to the inverse of `m`. Returns false when `m` is singular; then this is unchanged for 2x2 and
    /// holds a partial result for other sizes.
    pub fn set_inversed(&mut self, m: &Self) -> bool {
        const { assert!(ROWS == COLS) };
        if ROWS == 2 && COLS == 2 {
            let (a, b, c, d) = (m[(0, 0)], m[(0, 1)], m[(1, 0)], m[(1, 1)]);
            let det = difference_of_products(a, d, b, c);
            if det == 0.0 {
                return false;
            }
            self[(0, 0)] = d / det;
            self[(0, 1)] = -b / det;
            self[(1, 0)] = -c / det;
            self[(1, 1)] = a / det;
            return true;
        }
        let mut copy = *m;
        self.set_identity();
        gaussian_elimination(&mut copy, self, 1.0e-16)
    }

    /// The inverse. See [`Self::set_inversed`] for a singular matrix; C++ leaves a 2x2 result undefined, here it
    /// is zero.
    #[inline]
    pub fn inversed(&self) -> Self {
        let mut m = Self::zero();
        m.set_inversed(self);
        m
    }

    /// A column.
    #[inline(always)]
    pub fn get_column(&self, column: usize) -> &Vector<ROWS> {
        &self.0[column]
    }

    /// A column, to change it.
    #[inline(always)]
    pub fn get_column_mut(&mut self, column: usize) -> &mut Vector<ROWS> {
        &mut self.0[column]
    }
}

impl<const ROWS: usize, const COLS: usize> AnyMatrix for Matrix<ROWS, COLS> {
    #[inline(always)]
    fn get_rows(&self) -> usize {
        ROWS
    }

    #[inline(always)]
    fn get_cols(&self) -> usize {
        COLS
    }
}

impl<const ROWS: usize, const COLS: usize> Index<(usize, usize)> for Matrix<ROWS, COLS> {
    type Output = f32;

    #[inline(always)]
    fn index(&self, (row, column): (usize, usize)) -> &f32 {
        &self.0[column].0[row]
    }
}

impl<const ROWS: usize, const COLS: usize> IndexMut<(usize, usize)> for Matrix<ROWS, COLS> {
    #[inline(always)]
    fn index_mut(&mut self, (row, column): (usize, usize)) -> &mut f32 {
        &mut self.0[column].0[row]
    }
}

impl<const ROWS: usize, const COLS: usize, const N: usize> Mul<Matrix<COLS, N>> for Matrix<ROWS, COLS> {
    type Output = Matrix<ROWS, N>;

    #[inline]
    fn mul(self, rhs: Matrix<COLS, N>) -> Matrix<ROWS, N> {
        Matrix(rhs.0.map(|column| self * column))
    }
}

impl<const ROWS: usize, const COLS: usize> Mul<Vector<COLS>> for Matrix<ROWS, COLS> {
    type Output = Vector<ROWS>;

    #[inline]
    fn mul(self, v: Vector<COLS>) -> Vector<ROWS> {
        let mut result = Vector::zero();
        for r in 0..ROWS {
            let mut dot = 0.0;
            for c in 0..COLS {
                dot += self.0[c].0[r] * v.0[c];
            }
            result.0[r] = dot;
        }
        result
    }
}

impl<const ROWS: usize, const COLS: usize> Mul<f32> for Matrix<ROWS, COLS> {
    type Output = Self;

    #[inline]
    fn mul(self, v: f32) -> Self {
        Self(self.0.map(|column| column * v))
    }
}

impl<const ROWS: usize, const COLS: usize> Mul<Matrix<ROWS, COLS>> for f32 {
    type Output = Matrix<ROWS, COLS>;

    #[inline]
    fn mul(self, m: Matrix<ROWS, COLS>) -> Matrix<ROWS, COLS> {
        m * self
    }
}

impl<const ROWS: usize, const COLS: usize> Add for Matrix<ROWS, COLS> {
    type Output = Self;

    #[inline]
    fn add(self, m: Self) -> Self {
        Self(std::array::from_fn(|c| self.0[c] + m.0[c]))
    }
}

impl<const ROWS: usize, const COLS: usize> Sub for Matrix<ROWS, COLS> {
    type Output = Self;

    #[inline]
    fn sub(self, m: Self) -> Self {
        Self(std::array::from_fn(|c| self.0[c] - m.0[c]))
    }
}

impl<const ROWS: usize, const COLS: usize> fmt::Display for Matrix<ROWS, COLS> {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        write!(f, "{}", self.0.map(|column| column.to_string()).join(", "))
    }
}

/// A matrix whose size is set at run time, stored as rows.
#[derive(Clone, Debug)]
pub struct DynMatrix {
    rows: usize,
    cols: usize,
    elements: Vec<f32>,
}

impl DynMatrix {
    /// A matrix of zeros. C++ leaves the elements undefined.
    pub fn new(rows: usize, cols: usize) -> Self {
        Self { rows, cols, elements: vec![0.0; rows * cols] }
    }
}

impl AnyMatrix for DynMatrix {
    #[inline(always)]
    fn get_rows(&self) -> usize {
        self.rows
    }

    #[inline(always)]
    fn get_cols(&self) -> usize {
        self.cols
    }
}

impl Index<(usize, usize)> for DynMatrix {
    type Output = f32;

    #[inline(always)]
    fn index(&self, (row, column): (usize, usize)) -> &f32 {
        debug_assert!(row < self.rows && column < self.cols);
        &self.elements[row * self.cols + column]
    }
}

impl IndexMut<(usize, usize)> for DynMatrix {
    #[inline(always)]
    fn index_mut(&mut self, (row, column): (usize, usize)) -> &mut f32 {
        debug_assert!(row < self.rows && column < self.cols);
        &mut self.elements[row * self.cols + column]
    }
}
