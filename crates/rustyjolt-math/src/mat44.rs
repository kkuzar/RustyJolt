// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Float4, Quat, Vec3, Vec4, tan};
use std::fmt;
use std::ops::{Add, AddAssign, Index, IndexMut, Mul, MulAssign, Neg, Sub};

/// The last column of a matrix without translation. Also the last row of a matrix that has only rotation, scale and
/// translation.
const UNIT_W: Vec4 = Vec4::new(0.0, 0.0, 0.0, 1.0);

/// A 4x4 matrix of floats in 4 columns. Its elements have the index `(row, column)`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct Mat44([Vec4; 4]);

impl Mat44 {
    /// Creates a matrix from its columns.
    #[inline(always)]
    pub const fn new(c1: Vec4, c2: Vec4, c3: Vec4, c4: Vec4) -> Self {
        Self([c1, c2, c3, c4])
    }

    /// Creates a matrix from 3 columns and a translation. C++: `Mat44(Vec4Arg, Vec4Arg, Vec4Arg, Vec3Arg)`.
    #[inline(always)]
    pub const fn with_translation(c1: Vec4, c2: Vec4, c3: Vec4, translation: Vec3) -> Self {
        Self([c1, c2, c3, Vec4::from_vec3(translation, 1.0)])
    }

    /// All zeros.
    #[inline(always)]
    pub const fn zero() -> Self {
        Self([Vec4::zero(), Vec4::zero(), Vec4::zero(), Vec4::zero()])
    }

    /// The identity matrix.
    #[inline(always)]
    pub const fn identity() -> Self {
        Self::translation(Vec3::zero())
    }

    /// All NaN. C++ calls it `sNaN`.
    #[inline(always)]
    pub const fn nan() -> Self {
        Self([Vec4::nan(), Vec4::nan(), Vec4::nan(), Vec4::nan()])
    }

    /// Loads the 4 columns.
    #[inline(always)]
    pub fn load_float4x4(v: &[Float4; 4]) -> Self {
        Self(v.map(Vec4::from))
    }

    /// The rotation of `x` radians around the X axis.
    #[inline(always)]
    pub fn rotation_x(x: f32) -> Self {
        let (s, c) = Vec4::replicate(x).sin_cos();
        let (s, c) = (s.get_x(), c.get_x());
        Self::new(Vec4::new(1.0, 0.0, 0.0, 0.0), Vec4::new(0.0, c, s, 0.0), Vec4::new(0.0, -s, c, 0.0), UNIT_W)
    }

    /// The rotation of `y` radians around the Y axis.
    #[inline(always)]
    pub fn rotation_y(y: f32) -> Self {
        let (s, c) = Vec4::replicate(y).sin_cos();
        let (s, c) = (s.get_x(), c.get_x());
        Self::new(Vec4::new(c, 0.0, -s, 0.0), Vec4::new(0.0, 1.0, 0.0, 0.0), Vec4::new(s, 0.0, c, 0.0), UNIT_W)
    }

    /// The rotation of `z` radians around the Z axis.
    #[inline(always)]
    pub fn rotation_z(z: f32) -> Self {
        let (s, c) = Vec4::replicate(z).sin_cos();
        let (s, c) = (s.get_x(), c.get_x());
        Self::new(Vec4::new(c, s, 0.0, 0.0), Vec4::new(-s, c, 0.0, 0.0), Vec4::new(0.0, 0.0, 1.0, 0.0), UNIT_W)
    }

    /// The rotation of a unit quaternion.
    #[inline(always)]
    pub fn rotation(quat: Quat) -> Self {
        debug_assert!(quat.is_normalized(1.0e-5));
        let [x, y, z, w] = quat.get_xyzw().0;
        let (tx, ty, tz) = (x + x, y + y, z + z);
        // The order of the operations is that of the SSE code
        Self::new(
            Vec4::new(1.0 - ty * y - tz * z, ty * x + tz * w, tx * z - ty * w, 0.0),
            Vec4::new(ty * x - tz * w, 1.0 - tz * z - tx * x, tz * y + tx * w, 0.0),
            Vec4::new(tx * z + ty * w, tz * y - tx * w, 1.0 - tx * x - ty * y, 0.0),
            UNIT_W,
        )
    }

    /// The rotation of `angle` radians around the unit vector `axis`. C++: `sRotation(Vec3Arg, float)`.
    #[inline(always)]
    pub fn rotation_axis_angle(axis: Vec3, angle: f32) -> Self {
        Self::rotation(Quat::rotation(axis, angle))
    }

    /// The matrix that translates.
    #[inline(always)]
    pub const fn translation(v: Vec3) -> Self {
        Self::with_translation(
            Vec4::new(1.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 1.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 1.0, 0.0),
            v,
        )
    }

    /// The matrix that rotates and then translates.
    #[inline(always)]
    pub fn rotation_translation(r: Quat, t: Vec3) -> Self {
        let mut m = Self::rotation(r);
        m.set_translation(t);
        m
    }

    /// The inverse of [`Mat44::rotation_translation`].
    #[inline(always)]
    pub fn inverse_rotation_translation(r: Quat, t: Vec3) -> Self {
        let mut m = Self::rotation(r.conjugated());
        m.set_translation(-m.multiply_3x3(t));
        m
    }

    /// The matrix that scales uniformly. C++: `sScale(float)`.
    #[inline(always)]
    pub const fn scale_uniform(scale: f32) -> Self {
        Self::scale(Vec3::replicate(scale))
    }

    /// The matrix that scales, with `(v, 1)` on its diagonal.
    #[inline(always)]
    pub const fn scale(v: Vec3) -> Self {
        Self::new(
            Vec4::new(v.get_x(), 0.0, 0.0, 0.0),
            Vec4::new(0.0, v.get_y(), 0.0, 0.0),
            Vec4::new(0.0, 0.0, v.get_z(), 0.0),
            UNIT_W,
        )
    }

    /// The outer product of `v1` and `v2`.
    #[inline(always)]
    pub fn outer_product(v1: Vec3, v2: Vec3) -> Self {
        let v1 = Vec4::from_vec3(v1, 0.0);
        Self::new(v1 * v2.splat_x(), v1 * v2.splat_y(), v1 * v2.splat_z(), UNIT_W)
    }

    /// The matrix that calculates a cross product: `a x b = cross_product(a) * b`.
    #[inline(always)]
    pub fn cross_product(v: Vec3) -> Self {
        let ([x, y, z, _], [nx, ny, nz, _]) = (v.0, (-v).0);
        Self::new(Vec4::new(0.0, z, ny, 0.0), Vec4::new(nz, 0.0, x, 0.0), Vec4::new(y, nx, 0.0, 0.0), UNIT_W)
    }

    /// The matrix with `m * p = q * p` for all quaternions `p`.
    #[inline(always)]
    pub fn quat_left_multiply(q: Quat) -> Self {
        let q = q.get_xyzw();
        Self::new(
            q.swizzle::<3, 2, 1, 0>().flip_sign::<1, 1, -1, -1>(),
            q.swizzle::<2, 3, 0, 1>().flip_sign::<-1, 1, 1, -1>(),
            q.swizzle::<1, 0, 3, 2>().flip_sign::<1, -1, 1, -1>(),
            q,
        )
    }

    /// The matrix with `m * p = p * q` for all quaternions `p`.
    #[inline(always)]
    pub fn quat_right_multiply(q: Quat) -> Self {
        let q = q.get_xyzw();
        Self::new(
            q.swizzle::<3, 2, 1, 0>().flip_sign::<1, -1, 1, -1>(),
            q.swizzle::<2, 3, 0, 1>().flip_sign::<1, 1, -1, -1>(),
            q.swizzle::<1, 0, 3, 2>().flip_sign::<-1, 1, 1, -1>(),
            q,
        )
    }

    /// The matrix from world space to the view space of a camera at `pos` that looks at `target`.
    #[inline(always)]
    pub fn look_at(pos: Vec3, target: Vec3, up: Vec3) -> Self {
        let direction = (target - pos).normalized_or(-Vec3::axis_z());
        let right = direction.cross(up).normalized_or(Vec3::axis_x());
        let up = right.cross(direction);
        Self::with_translation(
            Vec4::from_vec3(right, 0.0),
            Vec4::from_vec3(up, 0.0),
            Vec4::from_vec3(-direction, 0.0),
            pos,
        )
        .inversed_rotation_translation()
    }

    /// A right-handed perspective projection.
    #[inline(always)]
    pub fn perspective(fov_y: f32, aspect: f32, near: f32, far: f32) -> Self {
        let height = 1.0 / tan(0.5 * fov_y);
        let width = height / aspect;
        let range = far / (near - far);
        Self::new(
            Vec4::new(width, 0.0, 0.0, 0.0),
            Vec4::new(0.0, height, 0.0, 0.0),
            Vec4::new(0.0, 0.0, range, -1.0),
            Vec4::new(0.0, 0.0, range * near, 0.0),
        )
    }

    /// Tests if the squared distance between each pair of columns is at most `max_dist_sq`. The default of C++ is
    /// 1.0e-12.
    #[inline(always)]
    pub fn is_close(self, m: Self, max_dist_sq: f32) -> bool {
        (0..4).all(|i| self.0[i].is_close(m.0[i], max_dist_sq))
    }

    /// `v.x * column 0 + v.y * column 1 + v.z * column 2`
    #[inline(always)]
    pub(crate) fn multiply_columns(self, v: Vec4) -> Vec4 {
        self.0[0] * v.splat_x() + self.0[1] * v.splat_y() + self.0[2] * v.splat_z()
    }

    /// Asserts that the bottom row of the 3x3 part is zero.
    #[inline(always)]
    fn assert_no_bottom_row(self) {
        debug_assert!(self.0[..3].iter().all(|c| c.get_w() == 0.0));
    }

    /// Multiplies the 3x3 part with a vector.
    #[inline(always)]
    pub fn multiply_3x3(self, v: Vec3) -> Vec3 {
        self.multiply_columns(v.into()).into()
    }

    /// Multiplies the transpose of the 3x3 part with a vector.
    #[inline(always)]
    pub fn multiply_3x3_transposed(self, v: Vec3) -> Vec3 {
        self.transposed_3x3().multiply_3x3(v)
    }

    /// Multiplies the 3x3 parts of two matrices. C++: `Multiply3x3(Mat44Arg)`.
    #[inline(always)]
    pub fn multiply_3x3_mat(self, m: Self) -> Self {
        self.assert_no_bottom_row();
        let c = |i: usize| self.multiply_columns(m.0[i]);
        Self::new(c(0), c(1), c(2), UNIT_W)
    }

    /// Multiplies the transpose of the 3x3 part with the 3x3 part of `m`.
    #[inline(always)]
    pub fn multiply_3x3_left_transposed(self, m: Self) -> Self {
        self.transposed_3x3().multiply_3x3_mat(m)
    }

    /// Multiplies the 3x3 part with the transpose of the 3x3 part of `m`.
    #[inline(always)]
    pub fn multiply_3x3_right_transposed(self, m: Self) -> Self {
        self.multiply_3x3_mat(m.transposed_3x3())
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
    pub fn get_translation(self) -> Vec3 {
        self.get_column3(3)
    }

    /// Sets column 3.
    #[inline(always)]
    pub fn set_translation(&mut self, v: Vec3) {
        self.set_column3(3, v);
    }

    /// The diagonal of the 3x3 part.
    #[inline(always)]
    pub fn get_diagonal3(self) -> Vec3 {
        self.get_diagonal4().into()
    }

    /// Sets the diagonal of the 3x3 part.
    #[inline(always)]
    pub fn set_diagonal3(&mut self, v: Vec3) {
        for i in 0..3 {
            self.0[i][i] = v[i];
        }
    }

    /// The diagonal.
    #[inline(always)]
    pub fn get_diagonal4(self) -> Vec4 {
        Vec4::new(self.0[0][0], self.0[1][1], self.0[2][2], self.0[3][3])
    }

    /// Sets the diagonal.
    #[inline(always)]
    pub fn set_diagonal4(&mut self, v: Vec4) {
        for i in 0..4 {
            self.0[i][i] = v[i];
        }
    }

    /// The first 3 elements of a column.
    #[inline(always)]
    pub fn get_column3(self, column: usize) -> Vec3 {
        self.0[column].into()
    }

    /// Sets a column. The last element becomes 1 for column 3, else 0.
    #[inline(always)]
    pub fn set_column3(&mut self, column: usize, v: Vec3) {
        self.0[column] = Vec4::from_vec3(v, if column == 3 { 1.0 } else { 0.0 });
    }

    /// A column.
    #[inline(always)]
    pub fn get_column4(self, column: usize) -> Vec4 {
        self.0[column]
    }

    /// Sets a column.
    #[inline(always)]
    pub fn set_column4(&mut self, column: usize, v: Vec4) {
        self.0[column] = v;
    }

    /// The 4 columns for storage.
    #[inline(always)]
    pub fn store_float4x4(self) -> [Float4; 4] {
        self.0.map(Vec4::store_float4)
    }

    /// The transpose.
    #[inline(always)]
    pub fn transposed(self) -> Self {
        let row = |r: usize| Vec4::new(self.0[0][r], self.0[1][r], self.0[2][r], self.0[3][r]);
        Self::new(row(0), row(1), row(2), row(3))
    }

    /// The transpose of the 3x3 part.
    #[inline(always)]
    pub fn transposed_3x3(self) -> Self {
        let row = |r: usize| Vec4::new(self.0[0][r], self.0[1][r], self.0[2][r], 0.0);
        Self::new(row(0), row(1), row(2), UNIT_W)
    }

    /// The inverse.
    #[inline(always)]
    pub fn inversed(self) -> Self {
        // Streaming SIMD Extensions - Inverse of 4x4 Matrix:
        // http://download.intel.com/design/PentiumIII/sml/24504301.pdf
        // With a division instead of an approximate reciprocal
        let swap_pairs = |v: Vec4| v.swizzle::<1, 0, 3, 2>();
        let swap_halves = |v: Vec4| v.swizzle::<2, 3, 0, 1>();

        let [row0, row1, mut row2, row3] = self.transposed().0;
        let row1 = swap_halves(row1);
        let row3 = swap_halves(row3);

        let t = swap_pairs(row2 * row3);
        let mut minor0 = row1 * t;
        let mut minor1 = row0 * t;
        let t = swap_halves(t);
        minor0 = row1 * t - minor0;
        minor1 = swap_halves(row0 * t - minor1);

        let t = swap_pairs(row1 * row2);
        minor0 = row3 * t + minor0;
        let mut minor3 = row0 * t;
        let t = swap_halves(t);
        minor0 -= row3 * t;
        minor3 = swap_halves(row0 * t - minor3);

        let t = swap_pairs(swap_halves(row1) * row3);
        row2 = swap_halves(row2);
        minor0 = row2 * t + minor0;
        let mut minor2 = row0 * t;
        let t = swap_halves(t);
        minor0 -= row2 * t;
        minor2 = swap_halves(row0 * t - minor2);

        let t = swap_pairs(row0 * row1);
        minor2 = row3 * t + minor2;
        minor3 = row2 * t - minor3;
        let t = swap_halves(t);
        minor2 = row3 * t - minor2;
        minor3 -= row2 * t;

        let t = swap_pairs(row0 * row3);
        minor1 -= row2 * t;
        minor2 = row1 * t + minor2;
        let t = swap_halves(t);
        minor1 = row2 * t + minor1;
        minor2 -= row1 * t;

        let t = swap_pairs(row0 * row2);
        minor1 = row3 * t + minor1;
        minor3 -= row1 * t;
        let t = swap_halves(t);
        minor1 -= row3 * t;
        minor3 = row1 * t + minor3;

        let inv_det = 1.0 / row0.dot(minor0);
        Self::new(minor0 * inv_det, minor1 * inv_det, minor2 * inv_det, minor3 * inv_det)
    }

    /// The inverse of a matrix that has only rotation and translation.
    #[inline(always)]
    pub fn inversed_rotation_translation(self) -> Self {
        let mut m = self.transposed_3x3();
        m.set_translation(-m.multiply_3x3(self.get_translation()));
        m
    }

    /// The determinant of the 3x3 part.
    #[inline(always)]
    pub fn get_determinant_3x3(self) -> f32 {
        self.get_axis_x().dot(self.get_axis_y().cross_precise(self.get_axis_z()))
    }

    /// The adjoint of the 3x3 part.
    #[inline(always)]
    pub fn adjointed_3x3(self) -> Self {
        // Elements (row, a), (row, b) and (row, c)
        let el =
            |row: usize, a: usize, b: usize, c: usize| Vec4::new(self.0[a][row], self.0[b][row], self.0[c][row], 0.0);
        Self::new(
            el(1, 1, 2, 0) * el(2, 2, 0, 1) - el(1, 2, 0, 1) * el(2, 1, 2, 0),
            el(0, 2, 0, 1) * el(2, 1, 2, 0) - el(0, 1, 2, 0) * el(2, 2, 0, 1),
            el(0, 1, 2, 0) * el(1, 2, 0, 1) - el(0, 2, 0, 1) * el(1, 1, 2, 0),
            UNIT_W,
        )
    }

    /// The inverse of the 3x3 part.
    #[inline(always)]
    pub fn inversed_3x3(self) -> Self {
        let det = self.get_determinant_3x3();
        let [c1, c2, c3, c4] = self.adjointed_3x3().0;
        Self::new(c1 / det, c2 / det, c3 / det, c4)
    }

    /// [`Mat44::inversed_3x3`], or `None` when the matrix is singular. C++ calls it `SetInversed3x3`.
    #[inline(always)]
    pub fn try_inversed_3x3(self) -> Option<Self> {
        if self.get_determinant_3x3() == 0.0 { None } else { Some(self.inversed_3x3()) }
    }

    /// The 3x3 part, for a matrix with zeros in the bottom row of that part.
    #[inline(always)]
    pub fn get_rotation(self) -> Self {
        self.assert_no_bottom_row();
        Self::new(self.0[0], self.0[1], self.0[2], UNIT_W)
    }

    /// The 3x3 part. The bottom row is made zero.
    #[inline(always)]
    pub fn get_rotation_safe(self) -> Self {
        let [x, y, z, _] = self.0;
        let clear_w = |v: Vec4| Vec4::from_vec3(v.into(), 0.0);
        Self::new(clear_w(x), clear_w(y), clear_w(z), UNIT_W)
    }

    /// Sets the first 3 columns.
    #[inline(always)]
    pub fn set_rotation(&mut self, rotation: Self) {
        self.0[..3].copy_from_slice(&rotation.0[..3]);
    }

    /// Converts a rotation to a quaternion.
    #[inline(always)]
    pub fn get_quaternion(self) -> Quat {
        let [x, y, z, _] = self.0;
        let tr = x[0] + y[1] + z[2];
        if tr >= 0.0 {
            let s = (tr + 1.0).sqrt();
            let is = 0.5 / s;
            return Quat::new((y[2] - z[1]) * is, (z[0] - x[2]) * is, (x[1] - y[0]) * is, 0.5 * s);
        }

        // Start with the highest element of the diagonal
        let i = if y[1] > x[0] { 1 } else { 0 };
        let i = if z[2] > self.0[i][i] { 2 } else { i };
        match i {
            0 => {
                let s = (x[0] - (y[1] + z[2]) + 1.0).sqrt();
                let is = 0.5 / s;
                Quat::new(0.5 * s, (y[0] + x[1]) * is, (x[2] + z[0]) * is, (y[2] - z[1]) * is)
            }
            1 => {
                let s = (y[1] - (z[2] + x[0]) + 1.0).sqrt();
                let is = 0.5 / s;
                Quat::new((y[0] + x[1]) * is, 0.5 * s, (z[1] + y[2]) * is, (z[0] - x[2]) * is)
            }
            _ => {
                let s = (z[2] - (x[0] + y[1]) + 1.0).sqrt();
                let is = 0.5 / s;
                Quat::new((x[2] + z[0]) * is, (z[1] + y[2]) * is, 0.5 * s, (x[1] - y[0]) * is)
            }
        }
    }

    /// The matrix that transforms a direction (a normal) with the same transform as this matrix. It does not keep
    /// the length.
    #[inline(always)]
    pub fn get_direction_preserving_matrix(self) -> Self {
        self.get_rotation().inversed_3x3().transposed_3x3()
    }

    /// `self * translation(t)`
    #[inline(always)]
    pub fn pre_translated(self, t: Vec3) -> Self {
        Self::with_translation(self.0[0], self.0[1], self.0[2], self.get_translation() + self.multiply_3x3(t))
    }

    /// `translation(t) * self`
    #[inline(always)]
    pub fn post_translated(self, t: Vec3) -> Self {
        Self::with_translation(self.0[0], self.0[1], self.0[2], self.get_translation() + t)
    }

    /// `self * scale(scale)`
    #[inline(always)]
    pub fn pre_scaled(self, scale: Vec3) -> Self {
        let [x, y, z, w] = self.0;
        Self::new(scale.get_x() * x, scale.get_y() * y, scale.get_z() * z, w)
    }

    /// `scale(scale) * self`
    #[inline(always)]
    pub fn post_scaled(self, scale: Vec3) -> Self {
        let scale = Vec4::from_vec3(scale, 1.0);
        Self(self.0.map(|c| scale * c))
    }

    /// Splits the matrix in a rotation and translation, and a scale: `self = result.0 * scale(result.1)`.
    ///
    /// This is only true for a matrix with perpendicular axes. Others are made orthogonal with the modified
    /// Gram-Schmidt algorithm (<https://en.wikipedia.org/wiki/Gram%E2%80%93Schmidt_process>).
    #[inline(always)]
    pub fn decompose(self) -> (Self, Vec3) {
        let x = self.get_axis_x();

        // Make the Y axis perpendicular to X
        let mut y = self.get_axis_y();
        let x_dot_x = x.length_sq();
        y -= (x.dot(y) / x_dot_x) * x;

        // Make the Z axis perpendicular to X, then to Y
        let mut z = self.get_axis_z();
        z -= (x.dot(z) / x_dot_x) * x;
        let y_dot_y = y.length_sq();
        z -= (y.dot(z) / y_dot_y) * y;

        let z_dot_z = z.length_sq();
        let mut scale = Vec3::new(x_dot_x, y_dot_y, z_dot_z).sqrt();

        // If the axes are not right-handed, flip the Z axis
        if x.cross(y).dot(z) < 0.0 {
            scale.set_z(-scale.get_z());
        }

        let rotation = Self::new(
            Vec4::from_vec3(x / scale.get_x(), 0.0),
            Vec4::from_vec3(y / scale.get_y(), 0.0),
            Vec4::from_vec3(z / scale.get_z(), 0.0),
            self.0[3],
        );
        (rotation, scale)
    }

    /// The matrix itself. It makes `RMat44::to_mat44` possible in both precisions.
    #[cfg(not(feature = "double-precision"))]
    #[inline(always)]
    pub fn to_mat44(self) -> Self {
        self
    }
}

impl Index<(usize, usize)> for Mat44 {
    type Output = f32;

    #[inline(always)]
    fn index(&self, (row, column): (usize, usize)) -> &f32 {
        &self.0[column][row]
    }
}

impl IndexMut<(usize, usize)> for Mat44 {
    #[inline(always)]
    fn index_mut(&mut self, (row, column): (usize, usize)) -> &mut f32 {
        &mut self.0[column][row]
    }
}

impl Mul for Mat44 {
    type Output = Self;

    #[inline(always)]
    fn mul(self, m: Self) -> Self {
        // Not `map`: it writes the columns to memory one float at a time, and the reader waits for 4 stores
        Self([self * m.0[0], self * m.0[1], self * m.0[2], self * m.0[3]])
    }
}

impl Mul<Vec4> for Mat44 {
    type Output = Vec4;

    #[inline(always)]
    fn mul(self, v: Vec4) -> Vec4 {
        self.multiply_columns(v) + self.0[3] * v.splat_w()
    }
}

/// Transforms a point: W of the vector is 1.
impl Mul<Vec3> for Mat44 {
    type Output = Vec3;

    #[inline(always)]
    #[allow(clippy::suspicious_arithmetic_impl)]
    fn mul(self, v: Vec3) -> Vec3 {
        (self.multiply_columns(v.into()) + self.0[3]).into()
    }
}

impl Mul<f32> for Mat44 {
    type Output = Self;

    #[inline(always)]
    fn mul(self, v: f32) -> Self {
        Self(self.0.map(|c| c * v))
    }
}

impl Mul<Mat44> for f32 {
    type Output = Mat44;

    #[inline(always)]
    fn mul(self, m: Mat44) -> Mat44 {
        m * self
    }
}

impl MulAssign<f32> for Mat44 {
    #[inline(always)]
    fn mul_assign(&mut self, v: f32) {
        *self = *self * v;
    }
}

impl Add for Mat44 {
    type Output = Self;

    #[inline(always)]
    fn add(self, m: Self) -> Self {
        Self(std::array::from_fn(|i| self.0[i] + m.0[i]))
    }
}

impl AddAssign for Mat44 {
    #[inline(always)]
    fn add_assign(&mut self, m: Self) {
        *self = *self + m;
    }
}

impl Sub for Mat44 {
    type Output = Self;

    #[inline(always)]
    fn sub(self, m: Self) -> Self {
        Self(std::array::from_fn(|i| self.0[i] - m.0[i]))
    }
}

/// The result is `0 - m`, so that zero stays positive.
impl Neg for Mat44 {
    type Output = Self;

    #[inline(always)]
    fn neg(self) -> Self {
        Self(self.0.map(|c| -c))
    }
}

impl fmt::Display for Mat44 {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        let [x, y, z, w] = self.0;
        write!(f, "{x}, {y}, {z}, {w}")
    }
}
