// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Float3, Float4, JPH_PI, UVec4, Vec3, Vec4, acos, asin, atan, atan2, sin, square, std_max};
use std::fmt;
use std::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

/// A quaternion `x i + y j + z k + w`. A rotation of `angle` around `axis` is the unit quaternion
/// `(axis * sin(angle / 2), cos(angle / 2))`.
///
/// Useful sources: <http://en.wikipedia.org/wiki/Quaternions_and_spatial_rotation> and
/// <http://www.euclideanspace.com/maths/geometry/rotations/conversions/quaternionToMatrix/index.htm>
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(transparent)]
pub struct Quat(Vec4);

impl Quat {
    /// Creates a quaternion from its components.
    #[inline(always)]
    pub const fn new(x: f32, y: f32, z: f32, w: f32) -> Self {
        Self(Vec4::new(x, y, z, w))
    }

    /// (0, 0, 0, 0)
    #[inline(always)]
    pub const fn zero() -> Self {
        Self(Vec4::zero())
    }

    /// The rotation that does nothing: (0, 0, 0, 1).
    #[inline(always)]
    pub const fn identity() -> Self {
        Self::new(0.0, 0.0, 0.0, 1.0)
    }

    /// Tests if the squared distance to `rhs` is at most `max_dist_sq`. The default of C++ is 1.0e-12.
    /// It does not check that `q` and `-q` are the same rotation.
    #[inline(always)]
    pub fn is_close(self, rhs: Self, max_dist_sq: f32) -> bool {
        self.0.is_close(rhs.0, max_dist_sq)
    }

    /// Tests if the squared length is 1 with a `tolerance`. The default of C++ is 1.0e-5.
    #[inline(always)]
    pub fn is_normalized(self, tolerance: f32) -> bool {
        self.0.is_normalized(tolerance)
    }

    /// Tests if any component is NaN.
    #[inline(always)]
    pub fn is_nan(self) -> bool {
        self.0.is_nan()
    }

    /// The X component (imaginary part i).
    #[inline(always)]
    pub const fn get_x(self) -> f32 {
        self.0.get_x()
    }

    /// The Y component (imaginary part j).
    #[inline(always)]
    pub const fn get_y(self) -> f32 {
        self.0.get_y()
    }

    /// The Z component (imaginary part k).
    #[inline(always)]
    pub const fn get_z(self) -> f32 {
        self.0.get_z()
    }

    /// The W component (real part).
    #[inline(always)]
    pub const fn get_w(self) -> f32 {
        self.0.get_w()
    }

    /// The imaginary part.
    #[inline(always)]
    pub fn get_xyz(self) -> Vec3 {
        self.0.into()
    }

    /// The quaternion as a `Vec4`.
    #[inline(always)]
    pub const fn get_xyzw(self) -> Vec4 {
        self.0
    }

    /// Sets the X component.
    #[inline(always)]
    pub fn set_x(&mut self, x: f32) {
        self.0.set_x(x);
    }

    /// Sets the Y component.
    #[inline(always)]
    pub fn set_y(&mut self, y: f32) {
        self.0.set_y(y);
    }

    /// Sets the Z component.
    #[inline(always)]
    pub fn set_z(&mut self, z: f32) {
        self.0.set_z(z);
    }

    /// Sets the W component.
    #[inline(always)]
    pub fn set_w(&mut self, w: f32) {
        self.0.set_w(w);
    }

    /// Sets all components.
    #[inline(always)]
    pub fn set(&mut self, x: f32, y: f32, z: f32, w: f32) {
        self.0.set(x, y, z, w);
    }

    /// The rotation of `angle` radians around the unit vector `axis`.
    #[inline(always)]
    pub fn rotation(axis: Vec3, angle: f32) -> Self {
        debug_assert!(axis.is_normalized(1.0e-6));
        let (s, c) = Vec4::replicate(0.5 * angle).sin_cos();
        Self(Vec4::select(Vec4::from(axis) * s, c, UVec4::new(0, 0, 0, !0)))
    }

    /// The axis and the angle of this rotation. The angle is in the range [0, pi].
    #[inline(always)]
    pub fn get_axis_angle(self) -> (Vec3, f32) {
        debug_assert!(self.is_normalized(1.0e-5));
        let w_pos = self.ensure_w_positive();
        let abs_w = w_pos.get_w();
        if abs_w >= 1.0 {
            (Vec3::zero(), 0.0)
        } else {
            (w_pos.get_xyz().normalized_or(Vec3::zero()), 2.0 * acos(abs_w))
        }
    }

    /// The angular velocity that gives this rotation after `delta_time`, starting from the identity.
    #[inline(always)]
    pub fn get_angular_velocity(self, delta_time: f32) -> Vec3 {
        debug_assert!(self.is_normalized(1.0e-5));

        // w = cos(angle / 2) must be positive to get an angle in the range [0, pi]
        let w_pos = self.ensure_w_positive();

        // The imaginary part is axis * sin(angle / 2). Use sin(x) = x when it is small: near w = 1 the calculation of
        // the angle below is inaccurate. The error here is at most sin(0.02) - 0.02 = 7e-5.
        let xyz = w_pos.get_xyz();
        let xyz_len_sq = xyz.length_sq();
        if xyz_len_sq < 4.0e-4 {
            return (2.0 / delta_time) * xyz;
        }

        // 2 * atan2(|xyz|, w) is more accurate, but takes twice the time
        let angle = 2.0 * acos(w_pos.get_w());
        (xyz / (xyz_len_sq.sqrt() * delta_time)) * angle
    }

    /// The rotation from the direction of `from` to the direction of `to` along the shortest path.
    /// See <https://www.euclideanspace.com/maths/algebra/vectors/angleBetween/index.htm>
    #[inline(always)]
    pub fn from_to(from: Vec3, to: Vec3) -> Self {
        // With sin(2a) = 2 sin(a) cos(a) and cos(2a) = cos(a)^2 - sin(a)^2 the rotation is, times 2 cos(angle / 2):
        // xyz = from x to, w = |from| |to| + from . to
        let len = (from.length_sq() * to.length_sq()).sqrt();
        let w = len + from.dot(to);
        if w == 0.0 {
            return if len == 0.0 {
                // One of the vectors has no length, so there is no rotation
                Self::identity()
            } else {
                // The vectors are opposite: take one of the many rotations of 180 degrees
                Self(Vec4::from_vec3(from.get_normalized_perpendicular(), 0.0))
            };
        }
        Self(Vec4::from_vec3(from.cross(to), w)).normalized()
    }

    /// A random rotation. `random` returns 32 random bits.
    #[inline(always)]
    pub fn random(mut random: impl FnMut() -> u32) -> Self {
        // Uniform Random Rotations - Graphics Gems III - Ken Shoemake
        let x0 = random() as f32 / u32::MAX as f32;
        let (r1, r2) = ((1.0 - x0).sqrt(), x0.sqrt());
        let theta1 = 2.0 * JPH_PI * random() as f32 / u32::MAX as f32;
        let theta2 = 2.0 * JPH_PI * random() as f32 / u32::MAX as f32;
        let (s, c) = Vec4::new(theta1, theta2, 0.0, 0.0).sin_cos();
        Self::new(s.get_x() * r1, c.get_x() * r1, s.get_y() * r2, c.get_y() * r2)
    }

    /// The rotation around X, then Y, then Z (RotZ * RotY * RotX), with angles in radians.
    #[inline(always)]
    pub fn euler_angles(angles: Vec3) -> Self {
        let (s, c) = Vec4::from(0.5 * angles).sin_cos();
        let [sx, sy, sz, _] = s.0;
        let [cx, cy, cz, _] = c.0;
        Self::new(
            cz * sx * cy - sz * cx * sy,
            cz * cx * sy + sz * sx * cy,
            sz * cx * cy - cz * sx * sy,
            cz * cx * cy + sz * sx * sy,
        )
    }

    /// The angles in radians of the rotations around X, then Y, then Z that give this rotation.
    #[inline(always)]
    pub fn get_euler_angles(self) -> Vec3 {
        let [x, y, z, w] = self.0.0;
        let y_sq = y * y;

        // X
        let t0 = 2.0 * (w * x + y * z);
        let t1 = 1.0 - 2.0 * (x * x + y_sq);

        // Y
        let t2 = 2.0 * (w * y - z * x);
        let t2 = if t2 > 1.0 { 1.0 } else { t2 };
        let t2 = if t2 < -1.0 { -1.0 } else { t2 };

        // Z
        let t3 = 2.0 * (w * z + x * y);
        let t4 = 1.0 - 2.0 * (y_sq + z * z);

        Vec3::new(atan2(t0, t1), asin(t2), atan2(t3, t4))
    }

    /// The squared length.
    #[inline(always)]
    pub fn length_sq(self) -> f32 {
        self.0.length_sq()
    }

    /// The length.
    #[inline(always)]
    pub fn length(self) -> f32 {
        self.0.length()
    }

    /// The quaternion divided by its length.
    #[inline(always)]
    pub fn normalized(self) -> Self {
        Self(self.0.normalized())
    }

    /// `(lhs, 0) * rhs`
    #[inline(always)]
    pub fn multiply_imaginary(lhs: Vec3, rhs: Self) -> Self {
        // [(aw+bz)-cy, (bw+cx)-az, (cw+ay)-bx, -(ax+by)-cz]
        let (abc, xyzw) = (Vec4::from(lhs), rhs.0);
        let sum = abc.swizzle::<0, 1, 2, 0>() * xyzw.swizzle::<3, 3, 3, 0>()
            + abc.swizzle::<1, 2, 0, 1>() * xyzw.swizzle::<2, 0, 1, 1>();
        Self(sum.flip_sign::<1, 1, 1, -1>() - abc.swizzle::<2, 0, 1, 2>() * xyzw.swizzle::<1, 2, 0, 2>())
    }

    /// Rotates a vector by the inverse of this rotation.
    #[inline(always)]
    pub fn inverse_rotate(self, v: Vec3) -> Vec3 {
        debug_assert!(self.is_normalized(1.0e-5));
        // As the multiplication with a vector, but with xyz negated in both cross products
        let xyz = self.get_xyz();
        let q_cross_p = v.cross(xyz);
        let q_cross_q_cross_p = q_cross_p.cross(xyz);
        let r = self.0.splat_w3() * q_cross_p + q_cross_q_cross_p;
        v + (r + r)
    }

    /// Rotates (1, 0, 0).
    #[inline(always)]
    pub fn rotate_axis_x(self) -> Vec3 {
        debug_assert!(self.is_normalized(2.0e-5));
        let t = self.0 + self.0;
        (t.splat_x() * self.0 + (t.splat_w() * self.0.swizzle::<3, 2, 1, 0>()).flip_sign::<1, 1, -1, 1>()
            - Vec4::new(1.0, 0.0, 0.0, 0.0))
        .into()
    }

    /// Rotates (0, 1, 0).
    #[inline(always)]
    pub fn rotate_axis_y(self) -> Vec3 {
        debug_assert!(self.is_normalized(2.0e-5));
        let t = self.0 + self.0;
        (t.splat_y() * self.0 + (t.splat_w() * self.0.swizzle::<2, 3, 0, 1>()).flip_sign::<-1, 1, 1, 1>()
            - Vec4::new(0.0, 1.0, 0.0, 0.0))
        .into()
    }

    /// Rotates (0, 0, 1).
    #[inline(always)]
    pub fn rotate_axis_z(self) -> Vec3 {
        debug_assert!(self.is_normalized(2.0e-5));
        let t = self.0 + self.0;
        (t.splat_z() * self.0 + (t.splat_w() * self.0.swizzle::<1, 0, 3, 2>()).flip_sign::<1, -1, 1, 1>()
            - Vec4::new(0.0, 0.0, 1.0, 0.0))
        .into()
    }

    /// The dot product.
    #[inline(always)]
    pub fn dot(self, rhs: Self) -> f32 {
        self.0.dot(rhs.0)
    }

    /// The conjugate (-x, -y, -z, w), which is the inverse of a unit quaternion.
    #[inline(always)]
    pub fn conjugated(self) -> Self {
        Self(self.0.flip_sign::<-1, -1, -1, 1>())
    }

    /// The conjugate divided by the length, as in C++. This is the inverse of a unit quaternion.
    #[inline(always)]
    pub fn inversed(self) -> Self {
        self.conjugated() / self.length()
    }

    /// The same rotation with a W that is not negative. Then X, Y and Z are enough to store the rotation:
    /// w = sqrt(1 - x^2 - y^2 - z^2).
    #[inline(always)]
    pub fn ensure_w_positive(self) -> Self {
        let sign = Vec4::and(self.0.splat_w(), Vec4::replicate(-0.0));
        Self(Vec4::xor(self.0, sign))
    }

    /// A quaternion that is perpendicular to this quaternion.
    #[inline(always)]
    pub fn get_perpendicular(self) -> Self {
        Self(self.0.swizzle::<1, 0, 3, 2>().flip_sign::<1, -1, 1, -1>())
    }

    /// The angle of the rotation around `axis`, see [`Quat::get_twist`].
    #[inline(always)]
    pub fn get_rotation_angle(self, axis: Vec3) -> f32 {
        let w = self.get_w();
        if w == 0.0 { JPH_PI } else { 2.0 * atan(self.get_xyz().dot(axis) / w) }
    }

    /// The part of the rotation that is around `axis`. Any rotation can be split up as `q = swing * twist`, where
    /// `twist` is `(w, xyz . axis * axis)` normalized and `swing` is `q * conjugated(twist)`.
    #[inline(always)]
    pub fn get_twist(self, axis: Vec3) -> Self {
        let twist = Self(Vec4::from_vec3(self.get_xyz().dot(axis) * axis, self.get_w()));
        let twist_len = twist.length_sq();
        if twist_len != 0.0 { twist / twist_len.sqrt() } else { Self::identity() }
    }

    /// Splits the rotation in `(swing, twist)` with `q = swing * twist`, where `twist` rotates around X and `swing`
    /// around Y and Z only.
    ///
    /// See: Gino van den Bergen - Rotational Joint Limits in Quaternion Space - GDC 2016
    #[inline(always)]
    pub fn get_swing_twist(self) -> (Self, Self) {
        let [x, y, z, w] = self.0.0;
        let s = (square(w) + square(x)).sqrt();
        if s != 0.0 {
            (Self::new(0.0, (w * y - x * z) / s, (w * z + x * y) / s, s), Self::new(x / s, 0.0, 0.0, w / s))
        } else {
            // If both x and w are zero, this must be a 180 degree rotation around either y or z
            (self, Self::identity())
        }
    }

    /// Linear interpolation for small steps, with `fraction` in the range [0, 1]. The result is not normalized.
    #[inline(always)]
    pub fn lerp(self, destination: Self, fraction: f32) -> Self {
        let scale0 = 1.0 - fraction;
        Self(scale0 * self.0 + fraction * destination.0)
    }

    /// Spherical linear interpolation along the shortest path, with `fraction` in the range [0, 1].
    #[inline(always)]
    pub fn slerp(self, destination: Self, fraction: f32) -> Self {
        // Difference at which to use lerp instead of slerp
        const DELTA: f32 = 0.0001;

        let mut sign_scale1 = 1.0;
        let mut cos_omega = self.dot(destination);
        if cos_omega < 0.0 {
            cos_omega = -cos_omega;
            sign_scale1 = -1.0;
        }

        let (scale0, scale1) = if 1.0 - cos_omega > DELTA {
            let omega = acos(cos_omega);
            let sin_omega = sin(omega);
            (sin((1.0 - fraction) * omega) / sin_omega, sign_scale1 * sin(fraction * omega) / sin_omega)
        } else {
            (1.0 - fraction, sign_scale1 * fraction)
        };
        Self(scale0 * self.0 + scale1 * destination.0).normalized()
    }

    /// Reverses [`Quat::store_float3`]. C++ calls it `sLoadFloat3Unsafe`.
    #[inline(always)]
    pub fn load_float3(v: Float3) -> Self {
        let v = Vec3::from(v);
        // The length of v can be a little above 1
        Self(Vec4::from_vec3(v, std_max(1.0 - v.length_sq(), 0.0).sqrt()))
    }

    /// X, Y and Z of [`Quat::ensure_w_positive`], for storage.
    #[inline(always)]
    pub fn store_float3(self) -> Float3 {
        debug_assert!(self.is_normalized(1.0e-5));
        self.ensure_w_positive().get_xyz().store_float3()
    }

    /// The components for storage.
    #[inline(always)]
    pub const fn store_float4(self) -> Float4 {
        self.0.store_float4()
    }

    /// Compresses a unit quaternion to 32 bits. The precision is around 0.5 degree.
    #[inline(always)]
    pub fn compress_unit_quat(self) -> u32 {
        self.0.compress_unit_vector()
    }

    /// Reverses [`Quat::compress_unit_quat`].
    #[inline(always)]
    pub fn decompress_unit_quat(value: u32) -> Self {
        Self(Vec4::decompress_unit_vector(value))
    }
}

impl From<Vec4> for Quat {
    #[inline(always)]
    fn from(v: Vec4) -> Self {
        Self(v)
    }
}

impl From<Float4> for Quat {
    #[inline(always)]
    fn from(v: Float4) -> Self {
        Self(v.into())
    }
}

/// `a * b` rotates by `b` first, then by `a`.
impl Mul for Quat {
    type Output = Self;

    #[inline(always)]
    fn mul(self, rhs: Self) -> Self {
        // [(aw+bz)+(dx-cy), (bw+cx)+(dy-az), (cw+ay)+(dz-bx), -(ax+by)+(dw-cz)]
        let (abcd, xyzw) = (self.0, rhs.0);
        let sum = abcd.swizzle::<0, 1, 2, 0>() * xyzw.swizzle::<3, 3, 3, 0>()
            + abcd.swizzle::<1, 2, 0, 1>() * xyzw.swizzle::<2, 0, 1, 1>();
        let difference = abcd.splat_w() * xyzw - abcd.swizzle::<2, 0, 1, 2>() * xyzw.swizzle::<1, 2, 0, 2>();
        Self(sum.flip_sign::<1, 1, 1, -1>() + difference)
    }
}

/// Rotates a vector.
impl Mul<Vec3> for Quat {
    type Output = Vec3;

    #[inline(always)]
    fn mul(self, v: Vec3) -> Vec3 {
        debug_assert!(self.is_normalized(1.0e-5));
        // Rodrigues formula: p' = p + 2 * (q.w * q.xyz x p + q.xyz x (q.xyz x p))
        // See: https://en.m.wikipedia.org/wiki/Euler%E2%80%93Rodrigues_formula
        let xyz = self.get_xyz();
        let q_cross_p = xyz.cross(v);
        let q_cross_q_cross_p = xyz.cross(q_cross_p);
        let r = self.0.splat_w3() * q_cross_p + q_cross_q_cross_p;
        v + (r + r)
    }
}

impl Mul<f32> for Quat {
    type Output = Self;

    #[inline(always)]
    fn mul(self, rhs: f32) -> Self {
        Self(self.0 * rhs)
    }
}

impl Mul<Quat> for f32 {
    type Output = Quat;

    #[inline(always)]
    fn mul(self, rhs: Quat) -> Quat {
        rhs * self
    }
}

impl Div<f32> for Quat {
    type Output = Self;

    #[inline(always)]
    fn div(self, rhs: f32) -> Self {
        Self(self.0 / rhs)
    }
}

impl Add for Quat {
    type Output = Self;

    #[inline(always)]
    fn add(self, rhs: Self) -> Self {
        Self(self.0 + rhs.0)
    }
}

impl Sub for Quat {
    type Output = Self;

    #[inline(always)]
    fn sub(self, rhs: Self) -> Self {
        Self(self.0 - rhs.0)
    }
}

/// The result is `0 - q`, so that zero stays positive.
impl Neg for Quat {
    type Output = Self;

    #[inline(always)]
    fn neg(self) -> Self {
        Self(-self.0)
    }
}

impl AddAssign for Quat {
    #[inline(always)]
    fn add_assign(&mut self, rhs: Self) {
        self.0 += rhs.0;
    }
}

impl SubAssign for Quat {
    #[inline(always)]
    fn sub_assign(&mut self, rhs: Self) {
        self.0 -= rhs.0;
    }
}

impl MulAssign<f32> for Quat {
    #[inline(always)]
    fn mul_assign(&mut self, rhs: f32) {
        self.0 *= rhs;
    }
}

impl DivAssign<f32> for Quat {
    #[inline(always)]
    fn div_assign(&mut self, rhs: f32) {
        self.0 /= rhs;
    }
}

impl fmt::Display for Quat {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        self.0.fmt(f)
    }
}
