// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{DVec3, Mat44, Quat, Vec3, Vec4};
use std::fmt;
use std::ops::Mul;

/// A 4x4 matrix with a rotation part of floats and a translation of doubles. The bottom row of the translation is
/// always 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct DMat44 {
    columns: [Vec4; 3],
    translation: DVec3,
}

impl DMat44 {
    /// Creates a matrix from 3 columns and a translation.
    #[inline(always)]
    pub const fn with_translation(c1: Vec4, c2: Vec4, c3: Vec4, translation: DVec3) -> Self {
        Self { columns: [c1, c2, c3], translation }
    }

    /// Creates a matrix from the first 3 columns of `rotation` and a translation. C++: `DMat44(Mat44Arg, DVec3Arg)`.
    #[inline(always)]
    pub fn from_rotation(rotation: Mat44, translation: DVec3) -> Self {
        let c = |i: usize| rotation.get_column4(i);
        Self::with_translation(c(0), c(1), c(2), translation)
    }

    /// All zeros, except the bottom row of the translation.
    #[inline(always)]
    pub const fn zero() -> Self {
        Self::with_translation(Vec4::zero(), Vec4::zero(), Vec4::zero(), DVec3::zero())
    }

    /// The identity matrix.
    #[inline(always)]
    pub const fn identity() -> Self {
        Self::translation(DVec3::zero())
    }

    /// The rotation of a unit quaternion.
    #[inline(always)]
    pub fn rotation(quat: Quat) -> Self {
        Self::rotation_translation(quat, DVec3::zero())
    }

    /// The matrix that translates.
    #[inline(always)]
    pub const fn translation(v: DVec3) -> Self {
        Self::with_translation(
            Vec4::new(1.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 1.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 1.0, 0.0),
            v,
        )
    }

    /// The matrix that rotates and then translates.
    #[inline(always)]
    pub fn rotation_translation(r: Quat, t: DVec3) -> Self {
        Self::from_rotation(Mat44::rotation(r), t)
    }

    /// The inverse of [`DMat44::rotation_translation`].
    #[inline(always)]
    pub fn inverse_rotation_translation(r: Quat, t: DVec3) -> Self {
        let mut m = Self::rotation(r.conjugated());
        m.translation = -m.multiply_3x3_d(t);
        m
    }

    /// The matrix that scales, with `(v, 1)` on its diagonal.
    #[inline(always)]
    pub fn scale(v: Vec3) -> Self {
        Self::from_rotation(Mat44::scale(v), DVec3::zero())
    }

    /// Converts to `Mat44`, rounded to nearest.
    #[inline(always)]
    pub fn to_mat44(self) -> Mat44 {
        let [x, y, z] = self.columns;
        Mat44::with_translation(x, y, z, self.translation.into())
    }

    /// Tests if the squared distance between each pair of columns is at most `max_dist_sq`. The default of C++ is
    /// 1.0e-12.
    #[inline(always)]
    pub fn is_close(self, m: Self, max_dist_sq: f32) -> bool {
        (0..3).all(|i| self.columns[i].is_close(m.columns[i], max_dist_sq))
            && self.translation.is_close(m.translation, f64::from(max_dist_sq))
    }

    /// Multiplies the 3x3 part with a vector.
    #[inline(always)]
    pub fn multiply_3x3(self, v: Vec3) -> Vec3 {
        self.get_rotation().multiply_3x3(v)
    }

    /// Multiplies the 3x3 part with a vector of doubles. C++: `Multiply3x3(DVec3Arg)`.
    #[inline(always)]
    pub fn multiply_3x3_d(self, v: DVec3) -> DVec3 {
        let [x, y, z] = self.columns.map(DVec3::from);
        x * v.get_x() + y * v.get_y() + z * v.get_z()
    }

    /// Multiplies the transpose of the 3x3 part with a vector.
    #[inline(always)]
    pub fn multiply_3x3_transposed(self, v: Vec3) -> Vec3 {
        self.get_rotation().multiply_3x3_transposed(v)
    }

    /// `self * scale(scale)`
    #[inline(always)]
    pub fn pre_scaled(self, scale: Vec3) -> Self {
        Self::from_rotation(self.get_rotation().pre_scaled(scale), self.translation)
    }

    /// `scale(scale) * self`
    #[inline(always)]
    pub fn post_scaled(self, scale: Vec3) -> Self {
        Self::from_rotation(self.get_rotation().post_scaled(scale), DVec3::from(scale) * self.translation)
    }

    /// `self * translation(t)`
    #[inline(always)]
    pub fn pre_translated(self, t: Vec3) -> Self {
        Self { translation: self.translation + self.multiply_3x3(t), ..self }
    }

    /// `self * translation(t)` with doubles. C++: `PreTranslated(DVec3Arg)`.
    #[inline(always)]
    pub fn pre_translated_d(self, t: DVec3) -> Self {
        Self { translation: self.translation + self.multiply_3x3_d(t), ..self }
    }

    /// `translation(t) * self`, where `t` is a `Vec3` or a `DVec3`.
    #[inline(always)]
    pub fn post_translated(self, t: impl Into<DVec3>) -> Self {
        Self { translation: self.translation + t.into(), ..self }
    }

    /// Column 0.
    #[inline(always)]
    pub fn get_axis_x(self) -> Vec3 {
        self.get_column3(0)
    }

    /// Sets column 0.
    #[inline(always)]
    pub fn set_axis_x(&mut self, v: Vec3) {
        self.set_column3(0, v);
    }

    /// Column 1.
    #[inline(always)]
    pub fn get_axis_y(self) -> Vec3 {
        self.get_column3(1)
    }

    /// Sets column 1.
    #[inline(always)]
    pub fn set_axis_y(&mut self, v: Vec3) {
        self.set_column3(1, v);
    }

    /// Column 2.
    #[inline(always)]
    pub fn get_axis_z(self) -> Vec3 {
        self.get_column3(2)
    }

    /// Sets column 2.
    #[inline(always)]
    pub fn set_axis_z(&mut self, v: Vec3) {
        self.set_column3(2, v);
    }

    /// Column 3.
    #[inline(always)]
    pub const fn get_translation(self) -> DVec3 {
        self.translation
    }

    /// Sets column 3.
    #[inline(always)]
    pub fn set_translation(&mut self, v: DVec3) {
        self.translation = v;
    }

    /// The first 3 elements of column 0, 1 or 2.
    #[inline(always)]
    pub fn get_column3(self, column: usize) -> Vec3 {
        self.columns[column].into()
    }

    /// Sets column 0, 1 or 2. The last element becomes 0.
    #[inline(always)]
    pub fn set_column3(&mut self, column: usize, v: Vec3) {
        self.columns[column] = Vec4::from_vec3(v, 0.0);
    }

    /// Column 0, 1 or 2.
    #[inline(always)]
    pub fn get_column4(self, column: usize) -> Vec4 {
        self.columns[column]
    }

    /// Sets column 0, 1 or 2.
    #[inline(always)]
    pub fn set_column4(&mut self, column: usize, v: Vec4) {
        self.columns[column] = v;
    }

    /// The transpose of the 3x3 part.
    #[inline(always)]
    pub fn transposed_3x3(self) -> Mat44 {
        self.get_rotation().transposed_3x3()
    }

    /// The inverse.
    #[inline(always)]
    pub fn inversed(self) -> Self {
        self.with_inverse(self.get_rotation().inversed_3x3())
    }

    /// The inverse of a matrix that has only rotation and translation.
    #[inline(always)]
    pub fn inversed_rotation_translation(self) -> Self {
        self.with_inverse(self.transposed_3x3())
    }

    /// The inverse, when `inverse` is the inverse of the 3x3 part.
    #[inline(always)]
    fn with_inverse(self, inverse: Mat44) -> Self {
        let mut m = Self::from_rotation(inverse, DVec3::zero());
        m.translation = -m.multiply_3x3_d(self.translation);
        m
    }

    /// The first 3 columns, without translation.
    #[inline(always)]
    pub fn get_rotation(self) -> Mat44 {
        let [x, y, z] = self.columns;
        Mat44::new(x, y, z, Vec4::new(0.0, 0.0, 0.0, 1.0))
    }

    /// Sets the first 3 columns.
    #[inline(always)]
    pub fn set_rotation(&mut self, rotation: Mat44) {
        *self = Self::from_rotation(rotation, self.translation);
    }

    /// Converts the rotation to a quaternion.
    #[inline(always)]
    pub fn get_quaternion(self) -> Quat {
        self.get_rotation().get_quaternion()
    }

    /// See [`Mat44::get_direction_preserving_matrix`].
    #[inline(always)]
    pub fn get_direction_preserving_matrix(self) -> Mat44 {
        self.get_rotation().inversed_3x3().transposed_3x3()
    }

    /// See [`Mat44::decompose`].
    #[inline(always)]
    pub fn decompose(self) -> (Self, Vec3) {
        let (rotation, scale) = self.get_rotation().decompose();
        (Self::from_rotation(rotation, self.translation), scale)
    }
}

impl From<Mat44> for DMat44 {
    #[inline(always)]
    fn from(m: Mat44) -> Self {
        Self::from_rotation(m, m.get_translation().into())
    }
}

/// Transforms a point. The rotation is done with floats.
impl Mul<Vec3> for DMat44 {
    type Output = DVec3;

    #[inline(always)]
    #[allow(clippy::suspicious_arithmetic_impl)]
    fn mul(self, v: Vec3) -> DVec3 {
        self.translation + self.multiply_3x3(v)
    }
}

/// Transforms a point.
impl Mul<DVec3> for DMat44 {
    type Output = DVec3;

    #[inline(always)]
    fn mul(self, v: DVec3) -> DVec3 {
        let [x, y, z] = self.columns.map(DVec3::from);
        self.translation + x * v.get_x() + y * v.get_y() + z * v.get_z()
    }
}

impl Mul<Mat44> for DMat44 {
    type Output = Self;

    #[inline(always)]
    fn mul(self, m: Mat44) -> Self {
        let rotation = self.get_rotation();
        let c = |i: usize| rotation.multiply_columns(m.get_column4(i));
        Self::with_translation(c(0), c(1), c(2), self * m.get_translation())
    }
}

impl Mul for DMat44 {
    type Output = Self;

    #[inline(always)]
    fn mul(self, m: Self) -> Self {
        let rotation = self.get_rotation();
        let c = |i: usize| rotation.multiply_columns(m.columns[i]);
        Self::with_translation(c(0), c(1), c(2), self * m.translation)
    }
}

impl fmt::Display for DMat44 {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        let [x, y, z] = self.columns;
        write!(f, "{x}, {y}, {z}, {}", self.translation)
    }
}
