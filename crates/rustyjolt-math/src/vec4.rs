// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Float4, JPH_PI, UVec4, Vec3, sse_max, sse_min, std_max};
use std::array::from_fn;
use std::fmt;
use std::hint::select_unpredictable;
use std::ops::{Index, IndexMut};

/// The sign bit of a float.
const SIGN: UVec4 = UVec4::replicate(0x8000_0000);

/// 4 floats.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C, align(16))]
pub struct Vec4(pub(crate) [f32; 4]);

impl Vec4 {
    /// Creates a vector from its components.
    #[inline(always)]
    pub const fn new(x: f32, y: f32, z: f32, w: f32) -> Self {
        Self([x, y, z, w])
    }

    /// Creates a vector from `v` and a W component. C++: `Vec4(Vec3Arg, float)`.
    #[inline(always)]
    pub const fn from_vec3(v: Vec3, w: f32) -> Self {
        Self([v.0[0], v.0[1], v.0[2], w])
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
        Self([f32::NAN, f32::NAN, f32::NAN, f32::NAN])
    }

    /// All components are `v`.
    #[inline(always)]
    pub const fn replicate(v: f32) -> Self {
        Self([v, v, v, v])
    }

    /// Loads the 4 floats that start `offsets * SCALE` bytes after the start of `base`. The byte offsets must be multiples of 4.
    #[inline(always)]
    pub fn gather_float4<const SCALE: usize>(base: &[f32], offsets: UVec4) -> Self {
        Self(offsets.0.map(|o| {
            debug_assert!((o as usize * SCALE).is_multiple_of(4));
            base[o as usize * SCALE / 4]
        }))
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

    /// `a == b` for each component.
    #[inline(always)]
    pub fn equals(a: Self, b: Self) -> UVec4 {
        UVec4::mask(|i| a.0[i] == b.0[i])
    }

    /// `a < b` for each component.
    #[inline(always)]
    pub fn less(a: Self, b: Self) -> UVec4 {
        UVec4::mask(|i| a.0[i] < b.0[i])
    }

    /// `a <= b` for each component.
    #[inline(always)]
    pub fn less_or_equal(a: Self, b: Self) -> UVec4 {
        UVec4::mask(|i| a.0[i] <= b.0[i])
    }

    /// `a > b` for each component.
    #[inline(always)]
    pub fn greater(a: Self, b: Self) -> UVec4 {
        UVec4::mask(|i| a.0[i] > b.0[i])
    }

    /// `a >= b` for each component.
    #[inline(always)]
    pub fn greater_or_equal(a: Self, b: Self) -> UVec4 {
        UVec4::mask(|i| a.0[i] >= b.0[i])
    }

    /// `mul1 * mul2 + add`, rounded twice as in the deterministic mode of C++.
    #[inline(always)]
    pub fn fused_multiply_add(mul1: Self, mul2: Self, add: Self) -> Self {
        mul1 * mul2 + add
    }

    /// Takes each component from `set` where the highest bit of `control` is set, else from `not_set`.
    #[inline(always)]
    pub fn select(not_set: Self, set: Self, control: UVec4) -> Self {
        Self(from_fn(|i| if control.0[i] >> 31 != 0 { set.0[i] } else { not_set.0[i] }))
    }

    /// Bitwise or.
    #[inline(always)]
    pub fn or(a: Self, b: Self) -> Self {
        UVec4::or(a.reinterpret_as_int(), b.reinterpret_as_int()).reinterpret_as_float()
    }

    /// Bitwise xor.
    #[inline(always)]
    pub fn xor(a: Self, b: Self) -> Self {
        UVec4::xor(a.reinterpret_as_int(), b.reinterpret_as_int()).reinterpret_as_float()
    }

    /// Bitwise and.
    #[inline(always)]
    pub fn and(a: Self, b: Self) -> Self {
        UVec4::and(a.reinterpret_as_int(), b.reinterpret_as_int()).reinterpret_as_float()
    }

    /// Sorts `value` from low to high and moves the components of `index` along.
    #[inline(always)]
    pub fn sort4(value: &mut Self, index: &mut UVec4) {
        Self::sort(value, index, f32::lt);
    }

    /// Sorts `value` from high to low and moves the components of `index` along.
    #[inline(always)]
    pub fn sort4_reverse(value: &mut Self, index: &mut UVec4) {
        Self::sort(value, index, f32::gt);
    }

    /// The sorting network of `sSort4`: <http://en.wikipedia.org/wiki/Sorting_network>. Conditional moves are faster
    /// than the shuffles of C++ here.
    #[inline(always)]
    fn sort(value: &mut Self, index: &mut UVec4, compare: impl Fn(&f32, &f32) -> bool) {
        let (mut v, mut idx) = (value.0, index.0);
        for (a, b) in [(0, 2), (1, 3), (0, 1), (2, 3), (1, 2)] {
            compare_exchange(&mut v, &mut idx, a, b, &compare);
        }
        (value.0, index.0) = (v, idx);
    }

    /// The X component.
    #[inline(always)]
    pub const fn get_x(self) -> f32 {
        self.0[0]
    }

    /// The Y component.
    #[inline(always)]
    pub const fn get_y(self) -> f32 {
        self.0[1]
    }

    /// The Z component.
    #[inline(always)]
    pub const fn get_z(self) -> f32 {
        self.0[2]
    }

    /// The W component.
    #[inline(always)]
    pub const fn get_w(self) -> f32 {
        self.0[3]
    }

    /// Sets the X component.
    #[inline(always)]
    pub fn set_x(&mut self, x: f32) {
        self.0[0] = x;
    }

    /// Sets the Y component.
    #[inline(always)]
    pub fn set_y(&mut self, y: f32) {
        self.0[1] = y;
    }

    /// Sets the Z component.
    #[inline(always)]
    pub fn set_z(&mut self, z: f32) {
        self.0[2] = z;
    }

    /// Sets the W component.
    #[inline(always)]
    pub fn set_w(&mut self, w: f32) {
        self.0[3] = w;
    }

    /// Sets all components.
    #[inline(always)]
    pub fn set(&mut self, x: f32, y: f32, z: f32, w: f32) {
        self.0 = [x, y, z, w];
    }

    /// Tests if the squared distance to `v` is at most `max_dist_sq`. The default of C++ is 1.0e-12.
    #[inline(always)]
    pub fn is_close(self, v: Self, max_dist_sq: f32) -> bool {
        (v - self).length_sq() <= max_dist_sq
    }

    /// Tests if the squared length is at most `max_dist_sq`. The default of C++ is 1.0e-12.
    #[inline(always)]
    pub fn is_near_zero(self, max_dist_sq: f32) -> bool {
        self.length_sq() <= max_dist_sq
    }

    /// Tests if the squared length is 1 with a `tolerance`. The default of C++ is 1.0e-6.
    #[inline(always)]
    pub fn is_normalized(self, tolerance: f32) -> bool {
        (self.length_sq() - 1.0).abs() <= tolerance
    }

    /// Tests if any component is NaN.
    #[inline(always)]
    pub fn is_nan(self) -> bool {
        self.0.into_iter().any(f32::is_nan)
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

    /// X in all components of a `Vec3`.
    #[inline(always)]
    pub fn splat_x3(self) -> Vec3 {
        Vec3([self.0[0], self.0[0], self.0[0], self.0[0]])
    }

    /// Y in all components of a `Vec3`.
    #[inline(always)]
    pub fn splat_y3(self) -> Vec3 {
        Vec3([self.0[1], self.0[1], self.0[1], self.0[1]])
    }

    /// Z in all components of a `Vec3`.
    #[inline(always)]
    pub fn splat_z3(self) -> Vec3 {
        Vec3([self.0[2], self.0[2], self.0[2], self.0[2]])
    }

    /// W in all components of a `Vec3`.
    #[inline(always)]
    pub fn splat_w3(self) -> Vec3 {
        Vec3([self.0[3], self.0[3], self.0[3], self.0[3]])
    }

    /// The index of the first component that has the lowest value, or 32 when a NaN hides it.
    #[inline(always)]
    pub fn get_lowest_component_index(self) -> usize {
        let v = Self::min(self, self.swizzle::<1, 0, 3, 2>());
        let v = Self::min(v, v.swizzle::<2, 3, 0, 1>());
        Self::equals(self, v).get_trues().trailing_zeros() as usize
    }

    /// The index of the first component that has the highest value, or 32 when a NaN hides it.
    #[inline(always)]
    pub fn get_highest_component_index(self) -> usize {
        let v = Self::max(self, self.swizzle::<1, 0, 3, 2>());
        let v = Self::max(v, v.swizzle::<2, 3, 0, 1>());
        Self::equals(self, v).get_trues().trailing_zeros() as usize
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

    /// `a * b - c * d` for each component, see [`crate::difference_of_products`].
    #[inline(always)]
    pub fn difference_of_products(a: Self, b: Self, c: Self, d: Self) -> Self {
        a * b - c * d
    }

    /// The dot product in all components.
    #[inline(always)]
    pub fn dot_v(self, rhs: Self) -> Self {
        Self::replicate(self.dot(rhs))
    }

    /// The dot product.
    #[inline(always)]
    pub fn dot(self, rhs: Self) -> f32 {
        (self * rhs).reduce_sum()
    }

    /// The squared length.
    #[inline(always)]
    pub fn length_sq(self) -> f32 {
        self.dot(self)
    }

    /// The length.
    #[inline(always)]
    pub fn length(self) -> f32 {
        self.length_sq().sqrt()
    }

    /// The vector divided by its length.
    #[inline(always)]
    pub fn normalized(self) -> Self {
        self / self.length()
    }

    /// The components for storage.
    #[inline(always)]
    pub const fn store_float4(self) -> Float4 {
        let [x, y, z, w] = self.0;
        Float4 { x, y, z, w }
    }

    /// Rounds each component towards zero. Like `_mm_cvttps_epi32`, it gives a signed integer, and 0x80000000 when
    /// the value does not fit.
    #[inline(always)]
    pub fn to_int(self) -> UVec4 {
        UVec4(self.0.map(|v| if v < 2147483648.0 { v as i32 as u32 } else { 0x8000_0000 }))
    }

    /// The same bits as integers.
    #[inline(always)]
    pub fn reinterpret_as_int(self) -> UVec4 {
        UVec4(self.0.map(f32::to_bits))
    }

    /// The sign bit of X in bit 0, of Y in bit 1, of Z in bit 2 and of W in bit 3.
    #[inline(always)]
    pub fn get_sign_bits(self) -> u32 {
        self.reinterpret_as_int().get_trues()
    }

    /// The lowest component.
    #[inline(always)]
    pub fn reduce_min(self) -> f32 {
        let [x, y, z, w] = self.0;
        sse_min(sse_min(x, y), sse_min(z, w))
    }

    /// The highest component.
    #[inline(always)]
    pub fn reduce_max(self) -> f32 {
        let [x, y, z, w] = self.0;
        sse_max(sse_max(x, y), sse_max(z, w))
    }

    /// The sum of the components, in the order `(x + y) + (z + w)`.
    #[inline(always)]
    pub fn reduce_sum(self) -> f32 {
        let [x, y, z, w] = self.0;
        (x + y) + (z + w)
    }

    /// The square root of each component.
    #[inline(always)]
    pub fn sqrt(self) -> Self {
        Self(self.0.map(f32::sqrt))
    }

    /// 1 or -1 for each component, from its sign bit.
    #[inline(always)]
    pub fn get_sign(self) -> Self {
        Self(self.0.map(|v| 1.0_f32.copysign(v)))
    }

    /// Flips the sign of the components whose parameter is -1. The others must be 1.
    #[inline(always)]
    pub fn flip_sign<const X: i32, const Y: i32, const Z: i32, const W: i32>(self) -> Self {
        const { assert!(X * X == 1 && Y * Y == 1 && Z * Z == 1 && W * W == 1) };
        let [x, y, z, w] = self.0;
        Self([
            if X > 0 { x } else { -x },
            if Y > 0 { y } else { -y },
            if Z > 0 { z } else { -z },
            if W > 0 { w } else { -w },
        ])
    }

    /// The sine and cosine of each component in radians.
    ///
    /// Based on `sinf.c` of the cephes library by Stephen L. Moshier (<http://www.moshier.net/>).
    #[inline(always)]
    pub fn sin_cos(self) -> (Self, Self) {
        // Make the argument positive and remember the sign for sin only, since cos is symmetric around 0
        let mut sin_sign = UVec4::and(self.reinterpret_as_int(), SIGN);
        let mut x = Self::xor(self, sin_sign.reinterpret_as_float());

        // x / (pi / 2) rounded to the nearest integer is the quadrant
        let quadrant = (0.6366197723675814 * x + Self::replicate(0.5)).to_int();

        // Make x relative to the quadrant: x = x - quadrant * pi / 2, in the range [-pi / 4, pi / 4].
        // pi / 2 is split in three parts (Cody-Waite) so that the first products are exact.
        let float_quadrant = quadrant.to_float();
        x = ((x - float_quadrant * 1.5703125) - float_quadrant * 0.0004837512969970703125)
            - float_quadrant * 7.549789948768648e-8;

        let x2 = x * x;

        // Taylor expansions: cos(x) = 1 - x^2/2! + x^4/4! - ... and sin(x) = x - x^3/3! + x^5/5! - ...
        let taylor_cos = ((2.443315711809948e-5 * x2 - Self::replicate(1.388731625493765e-3)) * x2
            + Self::replicate(4.166664568298827e-2))
            * x2
            * x2
            - 0.5 * x2
            + Self::one();
        let taylor_sin = ((-1.9515295891e-4 * x2 + Self::replicate(8.3321608736e-3)) * x2
            - Self::replicate(1.6666654611e-1))
            * x2
            * x
            + x;

        // The lowest 2 bits of the quadrant tell how to get the result from x', the value relative to the quadrant:
        //
        // quadrant  sin(x)    cos(x)
        // XXX00b    sin(x')   cos(x')
        // XXX01b    cos(x')  -sin(x')
        // XXX10b   -sin(x')  -cos(x')
        // XXX11b   -cos(x')   sin(x')
        let bit1 = quadrant.logical_shift_left::<31>();
        let bit2 = UVec4::and(quadrant.logical_shift_left::<30>(), SIGN);

        let s = Self::select(taylor_sin, taylor_cos, bit1);
        let c = Self::select(taylor_cos, taylor_sin, bit1);

        sin_sign = UVec4::xor(sin_sign, bit2);
        let cos_sign = UVec4::xor(bit1, bit2);

        (Self::xor(s, sin_sign.reinterpret_as_float()), Self::xor(c, cos_sign.reinterpret_as_float()))
    }

    /// The tangent of each component in radians. Based on `tanf.c` of the cephes library, see [`Vec4::sin_cos`].
    #[inline(always)]
    pub fn tan(self) -> Self {
        // Make the argument positive
        let tan_sign = Self::and(self, SIGN.reinterpret_as_float());
        let mut x = Self::xor(self, tan_sign);

        // Make x relative to the closest quadrant
        let quadrant = (0.6366197723675814 * x + Self::replicate(0.5)).to_int();
        let float_quadrant = quadrant.to_float();
        x = ((x - float_quadrant * 1.5703125) - float_quadrant * 0.0004837512969970703125)
            - float_quadrant * 7.549789948768648e-8;

        let x2 = x * x;

        // Roughly the Taylor expansion x + x^3/3 + 2*x^5/15 + 17*x^7/315 + 62*x^9/2835 + ...
        let tan = (((((9.38540185543e-3 * x2 + Self::replicate(3.11992232697e-3)) * x2
            + Self::replicate(2.44301354525e-2))
            * x2
            + Self::replicate(5.34112807005e-2))
            * x2
            + Self::replicate(1.33387994085e-1))
            * x2
            + Self::replicate(3.33331568548e-1))
            * x2
            * x
            + x;

        // The 2nd and 4th quadrant need the inverse
        let bit1 = quadrant.logical_shift_left::<31>();
        let tan = Self::select(tan, Self::replicate(-1.0) / tan, bit1);

        Self::xor(tan, tan_sign)
    }

    /// The arc sine of each component, in the range [-pi / 2, pi / 2]. The input is clamped to [-1, 1].
    /// Based on `asinf.c` of the cephes library.
    #[inline(always)]
    pub fn asin(self) -> Self {
        // Make the argument positive
        let asin_sign = Self::and(self, SIGN.reinterpret_as_float());
        let a = Self::xor(self, asin_sign);

        // Values slightly above 1 are common
        let a = Self::min(a, Self::one());

        // When |x| > 0.5 use the identity asin(x) = pi / 2 - 2 * asin(sqrt((1 - x) / 2))
        let z2 = 0.5 * (Self::one() - a);
        let greater = Self::greater(a, Self::replicate(0.5));
        let z = Self::select(a * a, z2, greater);
        let x = Self::select(a, z2.sqrt(), greater);

        // Polynomial approximation of asin
        let z = ((((4.2163199048e-2 * z + Self::replicate(2.4181311049e-2)) * z + Self::replicate(4.5470025998e-2))
            * z
            + Self::replicate(7.4953002686e-2))
            * z
            + Self::replicate(1.6666752422e-1))
            * z
            * x
            + x;

        let z = Self::select(z, Self::replicate(0.5 * JPH_PI) - (z + z), greater);
        Self::xor(z, asin_sign)
    }

    /// The arc cosine of each component, in the range [0, pi]. The input is clamped to [-1, 1].
    #[inline(always)]
    pub fn acos(self) -> Self {
        // Not the most accurate, but simple
        Self::replicate(0.5 * JPH_PI) - self.asin()
    }

    /// The arc tangent of each component, in the range [-pi / 2, pi / 2]. Based on `atanf.c` of the cephes library.
    #[inline(always)]
    pub fn atan(self) -> Self {
        // Make the argument positive
        let atan_sign = Self::and(self, SIGN.reinterpret_as_float());
        let x = Self::xor(self, atan_sign);

        // If x > tan(pi / 8)
        let greater1 = Self::greater(x, Self::replicate(0.4142135623730950));
        let x1 = (x - Self::one()) / (x + Self::one());

        // If x > tan(3 * pi / 8)
        let greater2 = Self::greater(x, Self::replicate(2.414213562373095));
        let x2 = Self::replicate(-1.0) / x;

        // Apply first if
        let x = Self::select(x, x1, greater1);
        let y = Self::select(Self::zero(), Self::replicate(0.25 * JPH_PI), greater1);

        // Apply second if
        let x = Self::select(x, x2, greater2);
        let y = Self::select(y, Self::replicate(0.5 * JPH_PI), greater2);

        // Polynomial approximation
        let z = x * x;
        let y = y
            + ((((8.05374449538e-2 * z - Self::replicate(1.38776856032e-1)) * z + Self::replicate(1.99777106478e-1))
                * z
                - Self::replicate(3.33329491539e-1))
                * z
                * x
                + x);

        Self::xor(y, atan_sign)
    }

    /// The arc tangent of `y / x` in the quadrant of (`x`, `y`), in the range [-pi, pi].
    #[inline(always)]
    pub fn atan2(y: Self, x: Self) -> Self {
        // Split x and y in absolute value and sign
        let y_sign = UVec4::and(y.reinterpret_as_int(), SIGN);
        let y_abs = Self::xor(y, y_sign.reinterpret_as_float());
        let x_sign = UVec4::and(x.reinterpret_as_int(), SIGN);
        let x_abs = Self::xor(x, x_sign.reinterpret_as_float());

        // Always divide smallest / largest to avoid dividing by zero
        let x_is_numerator = Self::less(x_abs, y_abs);
        let numerator = Self::select(y_abs, x_abs, x_is_numerator);
        let denominator = Self::select(x_abs, y_abs, x_is_numerator);
        let atan = (numerator / denominator).atan();

        // If this was x / y instead of y / x the result is pi / 2 - result
        let atan = Self::select(atan, Self::replicate(0.5 * JPH_PI) - atan, x_is_numerator);

        // Map to the correct quadrant: x_sign * y_sign * (atan - (x_sign < 0? pi : 0))
        let atan =
            atan - Self::and(x_sign.arithmetic_shift_right::<31>().reinterpret_as_float(), Self::replicate(JPH_PI));
        Self::xor(atan, UVec4::xor(x_sign, y_sign).reinterpret_as_float())
    }

    /// Compresses a unit vector to 32 bits. The precision is around 0.5e-3.
    #[inline(always)]
    pub fn compress_unit_vector(self) -> u32 {
        const SCALE: f32 = MAX_VALUE as f32 / (2.0 * ONE_OVER_SQRT2);

        // Store the sign bit. With NaN the index can be 32, where C++ reads outside of the vector
        let mut v = self;
        let max_element = v.abs().get_highest_component_index() % 4;
        let mut value = 0;
        if v[max_element] < 0.0 {
            value = 0x8000_0000;
            v = -v;
        }

        // Store the highest component
        value |= (max_element as u32) << 29;

        // Store the other three components in a compressed format
        let compressed = Self::clamp(
            (v + Self::replicate(ONE_OVER_SQRT2)) * SCALE + Self::replicate(0.5),
            Self::zero(),
            Self::replicate(MAX_VALUE as f32),
        )
        .to_int();
        let compressed = match max_element {
            0 => compressed.swizzle::<1, 2, 3, 2>(),
            1 => compressed.swizzle::<0, 2, 3, 2>(),
            2 => compressed.swizzle::<0, 1, 3, 2>(),
            _ => compressed,
        };
        value | compressed.get_x() | (compressed.get_y() << NUM_BITS) | (compressed.get_z() << (2 * NUM_BITS))
    }

    /// Reverses [`Vec4::compress_unit_vector`].
    #[inline(always)]
    pub fn decompress_unit_vector(value: u32) -> Self {
        const SCALE: f32 = 2.0 * ONE_OVER_SQRT2 / MAX_VALUE as f32;

        // Restore three components
        let restore = |shift: u32| (((value >> shift) & MASK) as i32 - (MAX_VALUE >> 1) as i32) as f32;
        let mut v = Self::new(restore(0), restore(NUM_BITS), restore(2 * NUM_BITS), 0.0) * SCALE;
        debug_assert!(v.get_w() == 0.0);

        // Restore the highest component
        v.set_w(std_max(1.0 - v.length_sq(), 0.0).sqrt());

        // Extract the sign
        if value & 0x8000_0000 != 0 {
            v = -v;
        }

        // Put the components in place
        match (value >> 29) & 3 {
            0 => v.swizzle::<3, 0, 1, 2>(),
            1 => v.swizzle::<0, 3, 1, 2>(),
            2 => v.swizzle::<0, 1, 3, 2>(),
            _ => v,
        }
    }
}

// The constants of `compress_unit_vector`
const ONE_OVER_SQRT2: f32 = 0.70710678;
const NUM_BITS: u32 = 9;
const MASK: u32 = (1 << NUM_BITS) - 1;
/// An odd number of values is needed to encode 0.
const MAX_VALUE: u32 = MASK - 1;

/// W becomes equal to Z.
impl From<Vec3> for Vec4 {
    #[inline(always)]
    fn from(v: Vec3) -> Self {
        Self(v.0)
    }
}

/// C++ calls it `sLoadFloat4`.
impl From<Float4> for Vec4 {
    #[inline(always)]
    fn from(v: Float4) -> Self {
        Self([v.x, v.y, v.z, v.w])
    }
}

impl Index<usize> for Vec4 {
    type Output = f32;

    #[inline(always)]
    fn index(&self, coordinate: usize) -> &f32 {
        &self.0[coordinate]
    }
}

impl IndexMut<usize> for Vec4 {
    #[inline(always)]
    fn index_mut(&mut self, coordinate: usize) -> &mut f32 {
        &mut self.0[coordinate]
    }
}

impl fmt::Display for Vec4 {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        let [x, y, z, w] = self.0;
        write!(f, "{x}, {y}, {z}, {w}")
    }
}

/// Exchanges the components `a` and `b` when they are not in order. It is not `inline(always)`, because the sort was
/// slower with that.
fn compare_exchange(v: &mut [f32; 4], idx: &mut [u32; 4], a: usize, b: usize, compare: &impl Fn(&f32, &f32) -> bool) {
    let c = compare(&v[b], &v[a]);
    (v[a], v[b]) = (select_unpredictable(c, v[b], v[a]), select_unpredictable(c, v[a], v[b]));
    (idx[a], idx[b]) = (select_unpredictable(c, idx[b], idx[a]), select_unpredictable(c, idx[a], idx[b]));
}

/// Run by `cargo kani -p rustyjolt-math`.
#[cfg(kani)]
mod proofs {
    use super::*;

    /// The parts of a compressed vector stay in their bits, and the highest component is the stored one.
    #[kani::proof]
    fn vec4_compress_unit_vector() {
        let v = Vec4::new(kani::any(), kani::any(), kani::any(), kani::any());
        kani::assume((0..4).all(|i| v[i].abs() <= 1.0));
        let value = v.compress_unit_vector();
        let highest = (value >> 29 & 3) as usize;
        assert!((0..4).all(|i| v[i].abs() <= v[highest].abs()));
        assert!((value >> 31 != 0) == (v[highest] < 0.0) && value >> 27 & 3 == 0);
        assert!((0..3).all(|i| value >> (i * NUM_BITS) & MASK <= MAX_VALUE));
        kani::cover!(value == 0x8000_0000 | 1 << 29 | MAX_VALUE, "the ends of the range");
    }

    /// All bits have a vector. That it is the right one needs a square root: a test looks at all values of a component.
    #[kani::proof]
    fn vec4_decompress_any_bits() {
        let v = Vec4::decompress_unit_vector(kani::any());
        kani::cover!(v[1] < -0.7);
    }

    /// Any input has a result, also NaN: C++ reads outside of the vector there.
    #[kani::proof]
    fn vec4_compress_any_vector() {
        let v = Vec4::new(kani::any(), kani::any(), kani::any(), kani::any());
        let (highest, lowest) = (v.get_highest_component_index(), v.get_lowest_component_index());
        assert!((highest < 4 || highest == 32) && (lowest < 4 || lowest == 32));
        if (0..4).all(|i| !v[i].is_nan()) {
            assert!((0..4).all(|i| v[lowest] <= v[i] && v[i] <= v[highest]));
        }
        v.compress_unit_vector();
        kani::cover!((0..4).all(|i| v[i].is_nan()));
    }

    /// Sorting gives the values in order with their indices, and a NaN never loses an index.
    #[kani::proof]
    fn vec4_sort4() {
        let values = Vec4::new(kani::any(), kani::any(), kani::any(), kani::any());
        let (mut sorted, mut index) = (values, UVec4::new(0, 1, 2, 3));
        Vec4::sort4(&mut sorted, &mut index);
        let index = index.store_int4();
        assert!((0..4).all(|i| index.contains(&i)));
        assert!((0..4).all(|i| sorted[i].to_bits() == values[index[i] as usize].to_bits()));
        if (0..4).all(|i| !values[i].is_nan()) {
            assert!(sorted[0] <= sorted[1] && sorted[1] <= sorted[2] && sorted[2] <= sorted[3]);
        }
        kani::cover!(index == [3, 2, 1, 0]);
    }
}
