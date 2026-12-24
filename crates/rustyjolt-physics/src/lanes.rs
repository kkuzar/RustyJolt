// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Vectors and matrices for the solver of the constraints that always stay in the registers for four floats: the
//! compiler splits a [`Vec3`] in three floats. The bits of X, Y and Z are those of [`Vec3`] and [`Mat44`]. W is 0.

use rustyjolt_math::{Mat44, Quat, Vec3, Vec4};
use std::ops::{Add, AddAssign, Div, Mul, MulAssign, Neg, Sub, SubAssign};
use wide::{bytemuck::cast, f32x4};

/// Four floats.
#[derive(Clone, Copy, Debug, Default)]
pub struct Lanes(f32x4);

/// W becomes 0.
impl From<Vec3> for Lanes {
    #[inline(always)]
    fn from(v: Vec3) -> Self {
        Self::new(v.get_x(), v.get_y(), v.get_z(), 0.0)
    }
}

impl From<Vec4> for Lanes {
    #[inline(always)]
    fn from(v: Vec4) -> Self {
        Self::new(v.get_x(), v.get_y(), v.get_z(), v.get_w())
    }
}

impl From<Quat> for Lanes {
    #[inline(always)]
    fn from(q: Quat) -> Self {
        q.get_xyzw().into()
    }
}

impl From<Lanes> for Vec3 {
    #[inline(always)]
    fn from(v: Lanes) -> Self {
        let [x, y, z, _] = v.to_array();
        Self::new(x, y, z)
    }
}

impl From<Lanes> for Vec4 {
    #[inline(always)]
    fn from(v: Lanes) -> Self {
        let [x, y, z, w] = v.to_array();
        Self::new(x, y, z, w)
    }
}

/// XY and ZW.
impl From<[u64; 2]> for Lanes {
    #[inline(always)]
    fn from(v: [u64; 2]) -> Self {
        Self(cast(v.map(f64::from_bits)))
    }
}

/// XY and ZW.
impl From<Lanes> for [u64; 2] {
    #[inline(always)]
    fn from(v: Lanes) -> Self {
        cast::<_, [f64; 2]>(v.0).map(f64::to_bits)
    }
}

macro_rules! operator {
    ($($trait:ident $function:ident)*) => {$(
        impl $trait for Lanes {
            type Output = Self;

            #[inline(always)]
            fn $function(self, v: Self) -> Self {
                Self($trait::$function(self.0, v.0))
            }
        }
    )*};
}

operator!(Add add Sub sub Mul mul Div div);

/// The result is `0 - v`, so that zero stays positive.
impl Neg for Lanes {
    type Output = Self;

    #[inline(always)]
    fn neg(self) -> Self {
        Self::zero() - self
    }
}

impl Mul<f32> for Lanes {
    type Output = Self;

    #[inline(always)]
    fn mul(self, v: f32) -> Self {
        self * Self::splat(v)
    }
}

impl Mul<Lanes> for f32 {
    type Output = Lanes;

    #[inline(always)]
    fn mul(self, v: Lanes) -> Lanes {
        v * self
    }
}

impl MulAssign<f32> for Lanes {
    #[inline(always)]
    fn mul_assign(&mut self, v: f32) {
        *self = *self * v;
    }
}

impl AddAssign for Lanes {
    #[inline(always)]
    fn add_assign(&mut self, v: Self) {
        *self = *self + v;
    }
}

impl SubAssign for Lanes {
    #[inline(always)]
    fn sub_assign(&mut self, v: Self) {
        *self = *self - v;
    }
}

impl Lanes {
    /// Creates a vector from its components.
    #[inline(always)]
    pub fn new(x: f32, y: f32, z: f32, w: f32) -> Self {
        Self(f32x4::from_array([x, y, z, w]))
    }

    /// `v` in all components. Not with `f32x4::splat`, which becomes a call of `memset_pattern16` on macOS.
    #[inline(always)]
    pub fn splat(v: f32) -> Self {
        Self::new(v, v, v, v)
    }

    /// Only zeros.
    #[inline(always)]
    pub fn zero() -> Self {
        Self::splat(0.0)
    }

    /// The components.
    #[inline(always)]
    pub fn to_array(self) -> [f32; 4] {
        self.0.to_array()
    }

    /// The components in another order.
    #[inline(always)]
    pub fn swizzle<const X: usize, const Y: usize, const Z: usize, const W: usize>(self) -> Self {
        let v = self.to_array();
        Self::new(v[X], v[Y], v[Z], v[W])
    }

    /// If X, Y and Z are 0.
    #[inline(always)]
    pub fn is_zero(self) -> bool {
        let [x, y, z, _] = self.to_array();
        x == 0.0 && y == 0.0 && z == 0.0
    }

    /// If X, Y or Z is not a number.
    pub fn is_nan(self) -> bool {
        Vec3::from(self).is_nan()
    }

    /// A bit for each lane: `self < v`.
    #[inline(always)]
    pub fn less(self, v: Self) -> u32 {
        self.0.simd_lt(v.0).to_bitmask()
    }

    /// A bit for each lane: `self <= v`.
    #[inline(always)]
    pub fn less_or_equal(self, v: Self) -> u32 {
        self.0.simd_le(v.0).to_bitmask()
    }

    /// `if a < b { x } else { y }` for each lane.
    #[inline(always)]
    pub fn select_less(a: Self, b: Self, x: Self, y: Self) -> Self {
        Self(a.0.simd_lt(b.0).bitselect(x.0, y.0))
    }

    /// The square root of each lane.
    #[inline(always)]
    pub fn sqrt(self) -> Self {
        Self(self.0.sqrt())
    }

    /// Rows from columns and columns from rows.
    #[inline(always)]
    pub fn transpose([a, b, c, d]: [Self; 4]) -> [Self; 4] {
        f32x4::transpose([a.0, b.0, c.0, d.0]).map(Self)
    }

    /// [`Vec3::cross`]
    #[inline(always)]
    pub fn cross(self, v: Self) -> Self {
        // With X in W a shuffle is two instructions, otherwise three
        (v.swizzle::<1, 2, 0, 0>() * self - self.swizzle::<1, 2, 0, 0>() * v).swizzle::<1, 2, 0, 3>()
    }

    /// As [`cross`](Self::cross) and faster, but W has no meaning. For a vector that is only multiplied by a matrix.
    #[inline(always)]
    pub fn cross_without_w(self, v: Self) -> Self {
        (v.swizzle::<1, 2, 0, 0>() * self - self.swizzle::<1, 2, 0, 0>() * v).swizzle::<1, 2, 0, 0>()
    }

    /// [`Vec3::reduce_sum`]
    #[inline(always)]
    pub fn sum(self) -> f32 {
        let [x, y, z, _] = self.to_array();
        (x + y) + (z + 0.0)
    }

    /// [`Vec3::length_sq`]
    #[inline(always)]
    pub fn length_sq(self) -> f32 {
        self.dot(self)
    }

    /// [`Vec3::dot`]
    #[inline(always)]
    pub fn dot(self, v: Self) -> f32 {
        (self * v).sum()
    }

    /// The product of two quaternions.
    #[inline(always)]
    pub fn multiply_quat(self, q: Self) -> Self {
        let sum = self.swizzle::<0, 1, 2, 0>() * q.swizzle::<3, 3, 3, 0>()
            + self.swizzle::<1, 2, 0, 1>() * q.swizzle::<2, 0, 1, 1>();
        let ([x, y, z, _], [_, _, _, w]) = (sum.to_array(), (-sum.0).to_array());
        let difference = self.swizzle::<3, 3, 3, 3>() * q - self.swizzle::<2, 0, 1, 2>() * q.swizzle::<1, 2, 0, 2>();
        Self::new(x, y, z, w) + difference
    }

    /// A quaternion divided by its length.
    #[inline(always)]
    pub fn normalized_quat(self) -> Self {
        let [x, y, z, w] = (self * self).to_array();
        self / Self::splat(((x + y) + (z + w)).sqrt())
    }
}

/// The 3x3 part of a matrix.
#[derive(Clone, Copy, Debug, Default)]
pub struct Columns(pub [Lanes; 3]);

impl From<Mat44> for Columns {
    #[inline(always)]
    fn from(m: Mat44) -> Self {
        Self([m.get_column4(0).into(), m.get_column4(1).into(), m.get_column4(2).into()])
    }
}

impl Columns {
    /// [`Mat44::rotation`]
    #[inline(always)]
    pub fn rotation(q: impl Into<Lanes>) -> Self {
        let q: Lanes = q.into();
        let t = q + q;
        let square = t * q;
        let d = Lanes::splat(1.0) - square.swizzle::<1, 2, 0, 3>() - square.swizzle::<2, 0, 1, 3>();
        let a = t.swizzle::<1, 2, 0, 3>() * q;
        let b = t.swizzle::<2, 0, 1, 3>() * q.swizzle::<3, 3, 3, 3>();
        let ([dx, dy, dz, _], [sx, sy, sz, _], [x, y, z, _]) = (d.to_array(), (a + b).to_array(), (a - b).to_array());
        Self([Lanes::new(dx, sx, z, 0.0), Lanes::new(x, dy, sy, 0.0), Lanes::new(sz, y, dz, 0.0)])
    }

    /// [`Mat44::cross_product`]
    #[inline(always)]
    pub fn cross_product(v: Lanes) -> Self {
        let ([x, y, z, _], [nx, ny, nz, _]) = (v.to_array(), (-v).to_array());
        Self([Lanes::new(0.0, z, ny, 0.0), Lanes::new(nz, 0.0, x, 0.0), Lanes::new(y, nx, 0.0, 0.0)])
    }

    /// `Mat44 * f32`
    #[inline(always)]
    pub fn scaled(&self, v: f32) -> Self {
        let [x, y, z] = self.0;
        Self([x * v, y * v, z * v])
    }

    /// [`Mat44::multiply_3x3`]
    #[inline(always)]
    pub fn multiply_3x3(&self, v: Lanes) -> Lanes {
        let ([x, y, z], v) = (self.0, v.to_array());
        x * v[0] + y * v[1] + z * v[2]
    }

    /// `Mat44 * Vec3` without a translation, which changes -0 to 0.
    #[inline(always)]
    pub fn transform(&self, v: Lanes) -> Lanes {
        self.multiply_3x3(v) + Lanes::zero()
    }

    /// [`Mat44::multiply_3x3_mat`]
    #[inline(always)]
    pub fn multiply(&self, m: &Self) -> Self {
        let [x, y, z] = m.0;
        Self([self.multiply_3x3(x), self.multiply_3x3(y), self.multiply_3x3(z)])
    }

    /// [`Mat44::multiply_3x3_right_transposed`]
    #[inline(always)]
    pub fn multiply_right_transposed(&self, m: &Self) -> Self {
        let [x, y, z] = self.0;
        let (a, b, c) = (m.0[0].to_array(), m.0[1].to_array(), m.0[2].to_array());
        let row = |i: usize| x * a[i] + y * b[i] + z * c[i];
        Self([row(0), row(1), row(2)])
    }

    /// The sum of two matrices.
    #[inline(always)]
    pub fn plus(&self, m: &Self) -> Self {
        Self([self.0[0] + m.0[0], self.0[1] + m.0[1], self.0[2] + m.0[2]])
    }

    /// [`Mat44::try_inversed_3x3`]
    #[inline(always)]
    pub fn try_inversed(&self) -> Option<Self> {
        let [x, y, z] = self.0;
        let det = x.dot(y.cross(z));
        if det == 0.0 {
            return None;
        }
        let [a, b, c, _] = Lanes::transpose([x, y, z, Lanes::zero()]);
        let (a1, a2) = (a.swizzle::<1, 2, 0, 3>(), a.swizzle::<2, 0, 1, 3>());
        let (b1, b2) = (b.swizzle::<1, 2, 0, 3>(), b.swizzle::<2, 0, 1, 3>());
        let (c1, c2) = (c.swizzle::<1, 2, 0, 3>(), c.swizzle::<2, 0, 1, 3>());
        let det = Lanes::splat(det);
        Some(Self([(b1 * c2 - b2 * c1) / det, (a2 * c1 - a1 * c2) / det, (a1 * b2 - a2 * b1) / det]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// All functions give the bits of the math library, also the sign of 0.
    #[test]
    fn same_bits_as_the_math_library() {
        const VALUES: [f32; 5] = [0.0, -0.0, 0.3, -0.7, 1.9];
        let vectors = || (0..125).map(|i| Vec3::new(VALUES[i % 5], VALUES[i / 5 % 5], VALUES[i / 25]));
        let bits = |v: Vec3| [0, 1, 2].map(|i| v[i].to_bits());
        let check = |a: Lanes, b: Vec3, name: &str| {
            assert_eq!(bits(a.into()), bits(b), "{name} {a:?} {b:?}");
            assert_eq!(a.to_array()[3], 0.0);
        };
        let check_matrix =
            |a: Columns, b: Mat44, name: &str| (0..3).for_each(|i| check(a.0[i], b.get_column3(i), name));
        for (i, v) in vectors().enumerate() {
            let q = Quat::new(v[0], v[1], v[2], VALUES[i % 4] + 0.1).normalized();
            let (m, columns) = (Mat44::rotation(q), Columns::rotation(q));
            check_matrix(columns, m, "rotation");
            let (n, cross_columns) = (Mat44::cross_product(v), Columns::cross_product(v.into()));
            check_matrix(cross_columns, n, "cross_product");
            check_matrix(columns.multiply(&cross_columns), m.multiply_3x3_mat(n), "multiply");
            check_matrix(
                cross_columns.multiply_right_transposed(&columns),
                n.multiply_3x3_right_transposed(m),
                "multiply_right_transposed",
            );
            check_matrix(columns.plus(&cross_columns), m + n, "plus");
            check_matrix(columns.try_inversed().unwrap(), m.try_inversed_3x3().unwrap(), "try_inversed");
            check_matrix(columns.scaled(-0.2), m * -0.2, "scaled");
            assert!(Columns::default().try_inversed().is_none());
            let quat_bits = |q: Quat| [q.get_x(), q.get_y(), q.get_z(), q.get_w()].map(f32::to_bits);
            // The W of the second product is -0 for some
            for p in [Quat::new(0.1, v[2], -0.0, v[1] - 0.2), Quat::new(0.1, 0.0, 0.0, -0.0)].map(Quat::normalized) {
                let product = Lanes::from(q.get_xyzw()).multiply_quat(p.get_xyzw().into());
                assert_eq!(product.to_array().map(f32::to_bits), quat_bits(q * p));
                assert_eq!(product.normalized_quat().to_array().map(f32::to_bits), quat_bits((q * p).normalized()));
            }
            for w in vectors() {
                check(Lanes::from(v).cross(w.into()), v.cross(w), "cross");
                assert_eq!(Lanes::from(v).dot(w.into()).to_bits(), v.dot(w).to_bits());
                check(columns.multiply_3x3(w.into()), m.multiply_3x3(w), "multiply_3x3");
                check(columns.transform(w.into()), m * w, "transform");
            }
        }
    }
}
