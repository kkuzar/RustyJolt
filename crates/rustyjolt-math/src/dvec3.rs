// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Double3, Vec3, Vec4, sse_max, sse_min};
use rustyjolt_core::{Hash, hash_combine_args};
use std::array::from_fn;
use std::fmt;
use std::ops::{Add, AddAssign, Index, Sub, SubAssign};

/// The bits of a double that a float does not have: 52 - 23 = 29 bits of the mantissa.
const MANTISSA_LOSS: u64 = (1 << 29) - 1;

/// 3 doubles. The hidden fourth component is always equal to Z, so that dividing by a `DVec3` does not divide by 0.
///
/// As the result of a comparison, a component is true when its highest bit is set.
#[derive(Clone, Copy, Debug, Default)]
#[repr(C, align(32))]
pub struct DVec3(pub(crate) [f64; 4]);

impl DVec3 {
    /// The value of a component that is true. C++ calls it `cTrue`.
    pub const TRUE: f64 = f64::from_bits(!0);
    /// The value of a component that is false. C++ calls it `cFalse`.
    pub const FALSE: f64 = 0.0;

    /// Creates a vector from its components.
    #[inline(always)]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self([x, y, z, z])
    }

    /// All zeros.
    #[inline(always)]
    pub const fn zero() -> Self {
        Self([0.0, 0.0, 0.0, 0.0])
    }

    /// All ones.
    #[inline(always)]
    pub const fn one() -> Self {
        Self([1.0, 1.0, 1.0, 1.0])
    }

    /// All NaN. C++ calls it `sNaN`.
    #[inline(always)]
    pub const fn nan() -> Self {
        Self([f64::NAN, f64::NAN, f64::NAN, f64::NAN])
    }

    /// (1, 0, 0)
    #[inline(always)]
    pub const fn axis_x() -> Self {
        Self::new(1.0, 0.0, 0.0)
    }

    /// (0, 1, 0)
    #[inline(always)]
    pub const fn axis_y() -> Self {
        Self::new(0.0, 1.0, 0.0)
    }

    /// (0, 0, 1)
    #[inline(always)]
    pub const fn axis_z() -> Self {
        Self::new(0.0, 0.0, 1.0)
    }

    /// All components are `v`.
    #[inline(always)]
    pub const fn replicate(v: f64) -> Self {
        Self([v, v, v, v])
    }

    /// The components for storage.
    #[inline(always)]
    pub const fn store_double3(self) -> Double3 {
        Double3 { x: self.0[0], y: self.0[1], z: self.0[2] }
    }

    /// Changes the vector so that the conversion to `Vec3` rounds towards zero.
    #[inline(always)]
    pub fn prepare_round_to_zero(self) -> Self {
        Self(self.0.map(|v| f64::from_bits(v.to_bits() & !MANTISSA_LOSS)))
    }

    /// Changes the vector so that the conversion to `Vec3` rounds away from zero.
    #[inline(always)]
    pub fn prepare_round_to_inf(self) -> Self {
        Self(self.0.map(|v| {
            let bits = v.to_bits();
            f64::from_bits(if bits & MANTISSA_LOSS == 0 { bits } else { bits | MANTISSA_LOSS })
        }))
    }

    /// Converts to `Vec3` and rounds down.
    #[inline(always)]
    pub fn to_vec3_round_down(self) -> Vec3 {
        let negative = Self::less(self, Self::zero());
        Self::select(self.prepare_round_to_zero(), self.prepare_round_to_inf(), negative).into()
    }

    /// Converts to `Vec3` and rounds up.
    #[inline(always)]
    pub fn to_vec3_round_up(self) -> Vec3 {
        let negative = Self::less(self, Self::zero());
        Self::select(self.prepare_round_to_inf(), self.prepare_round_to_zero(), negative).into()
    }

    /// Minimum of each component, `b` when they are equal or one is NaN.
    #[inline(always)]
    pub fn min(a: Self, b: Self) -> Self {
        Self(from_fn(|i| sse_min(a.0[i], b.0[i])))
    }

    /// Maximum of each component, `b` when they are equal or one is NaN.
    #[inline(always)]
    pub fn max(a: Self, b: Self) -> Self {
        Self(from_fn(|i| sse_max(a.0[i], b.0[i])))
    }

    /// Clamps each component between `min` and `max`.
    #[inline(always)]
    pub fn clamp(v: Self, min: Self, max: Self) -> Self {
        Self::max(Self::min(v, max), min)
    }

    /// [`DVec3::TRUE`] or [`DVec3::FALSE`] for each component.
    #[inline(always)]
    fn mask(f: impl Fn(usize) -> bool) -> Self {
        Self(from_fn(|i| if f(i) { Self::TRUE } else { Self::FALSE }))
    }

    /// `a == b` for each component.
    #[inline(always)]
    pub fn equals(a: Self, b: Self) -> Self {
        Self::mask(|i| a.0[i] == b.0[i])
    }

    /// `a < b` for each component.
    #[inline(always)]
    pub fn less(a: Self, b: Self) -> Self {
        Self::mask(|i| a.0[i] < b.0[i])
    }

    /// `a <= b` for each component.
    #[inline(always)]
    pub fn less_or_equal(a: Self, b: Self) -> Self {
        Self::mask(|i| a.0[i] <= b.0[i])
    }

    /// `a > b` for each component.
    #[inline(always)]
    pub fn greater(a: Self, b: Self) -> Self {
        Self::mask(|i| a.0[i] > b.0[i])
    }

    /// `a >= b` for each component.
    #[inline(always)]
    pub fn greater_or_equal(a: Self, b: Self) -> Self {
        Self::mask(|i| a.0[i] >= b.0[i])
    }

    /// `mul1 * mul2 + add`, rounded twice as in the deterministic mode of C++.
    #[inline(always)]
    pub fn fused_multiply_add(mul1: Self, mul2: Self, add: Self) -> Self {
        mul1 * mul2 + add
    }

    /// Takes each component from `set` where the highest bit of `control` is set, else from `not_set`.
    #[inline(always)]
    pub fn select(not_set: Self, set: Self, control: Self) -> Self {
        Self(from_fn(|i| if control.0[i].is_sign_negative() { set.0[i] } else { not_set.0[i] }))
    }

    /// Applies `f` to the bits of each component.
    #[inline(always)]
    fn bits(a: Self, b: Self, f: impl Fn(u64, u64) -> u64) -> Self {
        Self(from_fn(|i| f64::from_bits(f(a.0[i].to_bits(), b.0[i].to_bits()))))
    }

    /// Bitwise or.
    #[inline(always)]
    pub fn or(a: Self, b: Self) -> Self {
        Self::bits(a, b, |a, b| a | b)
    }

    /// Bitwise xor.
    #[inline(always)]
    pub fn xor(a: Self, b: Self) -> Self {
        Self::bits(a, b, |a, b| a ^ b)
    }

    /// Bitwise and.
    #[inline(always)]
    pub fn and(a: Self, b: Self) -> Self {
        Self::bits(a, b, |a, b| a & b)
    }

    /// Bit 0 is set when X is true, bit 1 when Y is true and bit 2 when Z is true.
    #[inline(always)]
    pub fn get_trues(self) -> u32 {
        let bit = |i: usize| u32::from(self.0[i].is_sign_negative()) << i;
        bit(0) | bit(1) | bit(2)
    }

    /// Tests if any component is true.
    #[inline(always)]
    pub fn test_any_true(self) -> bool {
        self.get_trues() != 0
    }

    /// Tests if all components are true.
    #[inline(always)]
    pub fn test_all_true(self) -> bool {
        self.get_trues() == 0b111
    }

    /// The X component.
    #[inline(always)]
    pub const fn get_x(self) -> f64 {
        self.0[0]
    }

    /// The Y component.
    #[inline(always)]
    pub const fn get_y(self) -> f64 {
        self.0[1]
    }

    /// The Z component.
    #[inline(always)]
    pub const fn get_z(self) -> f64 {
        self.0[2]
    }

    /// Sets the X component.
    #[inline(always)]
    pub fn set_x(&mut self, x: f64) {
        self.0[0] = x;
    }

    /// Sets the Y component.
    #[inline(always)]
    pub fn set_y(&mut self, y: f64) {
        self.0[1] = y;
    }

    /// Sets the Z component.
    #[inline(always)]
    pub fn set_z(&mut self, z: f64) {
        self.0[2] = z;
        self.0[3] = z;
    }

    /// Sets all components.
    #[inline(always)]
    pub fn set(&mut self, x: f64, y: f64, z: f64) {
        *self = Self::new(x, y, z);
    }

    /// Sets a component by index.
    #[inline(always)]
    pub fn set_component(&mut self, coordinate: usize, value: f64) {
        debug_assert!(coordinate < 3);
        self.0[coordinate] = value;
        self.0[3] = self.0[2];
    }

    /// Tests if the squared distance to `v` is at most `max_dist_sq`. The default of C++ is 1.0e-24.
    #[inline(always)]
    pub fn is_close(self, v: Self, max_dist_sq: f64) -> bool {
        (v - self).length_sq() <= max_dist_sq
    }

    /// Tests if the squared length is at most `max_dist_sq`. The default of C++ is 1.0e-24.
    #[inline(always)]
    pub fn is_near_zero(self, max_dist_sq: f64) -> bool {
        self.length_sq() <= max_dist_sq
    }

    /// Tests if the squared length is 1 with a `tolerance`. The default of C++ is 1.0e-12.
    #[inline(always)]
    pub fn is_normalized(self, tolerance: f64) -> bool {
        (self.length_sq() - 1.0).abs() <= tolerance
    }

    /// Tests if any component is NaN.
    #[inline(always)]
    pub fn is_nan(self) -> bool {
        self.0.into_iter().any(f64::is_nan)
    }

    /// Absolute value of each component. As with SSE4.1, -0 stays -0.
    #[inline(always)]
    pub fn abs(self) -> Self {
        Self::max(-self, self)
    }

    /// `1 / v` for each component.
    #[inline(always)]
    pub fn reciprocal(self) -> Self {
        Self::one() / self
    }

    /// The cross product.
    #[inline(always)]
    pub fn cross(self, rhs: Self) -> Self {
        let ([ax, ay, az, _], [bx, by, bz, _]) = (self.0, rhs.0);
        Self::new(ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx)
    }

    /// The dot product, in the order `(x + y) + z`.
    #[inline(always)]
    pub fn dot(self, rhs: Self) -> f64 {
        let [x, y, z, _] = (self * rhs).0;
        x + y + z
    }

    /// The squared length.
    #[inline(always)]
    pub fn length_sq(self) -> f64 {
        self.dot(self)
    }

    /// The length.
    #[inline(always)]
    pub fn length(self) -> f64 {
        self.length_sq().sqrt()
    }

    /// The vector divided by its length.
    #[inline(always)]
    pub fn normalized(self) -> Self {
        self / self.length()
    }

    /// The square root of each component.
    #[inline(always)]
    pub fn sqrt(self) -> Self {
        Self(self.0.map(f64::sqrt))
    }

    /// 1 or -1 for each component, from its sign bit.
    #[inline(always)]
    pub fn get_sign(self) -> Self {
        Self(self.0.map(|v| 1.0_f64.copysign(v)))
    }
}

/// Compares X, Y and Z.
impl PartialEq for DVec3 {
    #[inline(always)]
    fn eq(&self, rhs: &Self) -> bool {
        self.0[..3] == rhs.0[..3]
    }
}

impl Hash for DVec3 {
    fn get_hash(&self) -> u64 {
        hash_combine_args(&self.0[0], &self.0[1..3])
    }
}

impl From<Vec3> for DVec3 {
    #[inline(always)]
    fn from(v: Vec3) -> Self {
        Self(v.0.map(f64::from))
    }
}

/// Drops W.
impl From<Vec4> for DVec3 {
    #[inline(always)]
    fn from(v: Vec4) -> Self {
        Vec3::from(v).into()
    }
}

/// C++ also has `sLoadDouble3Unsafe` for this, which reads one double too many.
impl From<Double3> for DVec3 {
    #[inline(always)]
    fn from(v: Double3) -> Self {
        Self::new(v.x, v.y, v.z)
    }
}

impl Add<Vec3> for DVec3 {
    type Output = Self;

    #[inline(always)]
    fn add(self, rhs: Vec3) -> Self {
        self + Self::from(rhs)
    }
}

impl AddAssign<Vec3> for DVec3 {
    #[inline(always)]
    fn add_assign(&mut self, rhs: Vec3) {
        *self = *self + rhs;
    }
}

impl Sub<Vec3> for DVec3 {
    type Output = Self;

    #[inline(always)]
    fn sub(self, rhs: Vec3) -> Self {
        self - Self::from(rhs)
    }
}

impl SubAssign<Vec3> for DVec3 {
    #[inline(always)]
    fn sub_assign(&mut self, rhs: Vec3) {
        *self = *self - rhs;
    }
}

impl Index<usize> for DVec3 {
    type Output = f64;

    #[inline(always)]
    fn index(&self, coordinate: usize) -> &f64 {
        debug_assert!(coordinate < 3);
        &self.0[coordinate]
    }
}

impl fmt::Display for DVec3 {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        let [x, y, z, _] = self.0;
        write!(f, "{x}, {y}, {z}")
    }
}
