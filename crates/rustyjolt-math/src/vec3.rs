// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{DVec3, Float3, JPH_PI, UVec4, Vec4, square, sse_max, sse_min, std_max};
use rustyjolt_core::{Hash, hash_combine_args};
use std::fmt;
use std::ops::Index;
use std::sync::LazyLock;

/// 3 floats. The hidden fourth component is always equal to Z, so that dividing by a `Vec3` does not divide by 0.
#[derive(Clone, Copy, Debug, Default)]
#[repr(C, align(16))]
pub struct Vec3(pub(crate) [f32; 4]);

impl Vec3 {
    /// Creates a vector from its components.
    #[inline(always)]
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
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
        Self([f32::NAN, f32::NAN, f32::NAN, f32::NAN])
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
    pub const fn replicate(v: f32) -> Self {
        Self([v, v, v, v])
    }

    /// Minimum of each component, `b` when they are equal or one is NaN.
    #[inline(always)]
    pub fn min(a: Self, b: Self) -> Self {
        Self(Vec4::min(Vec4(a.0), Vec4(b.0)).0)
    }

    /// Maximum of each component, `b` when they are equal or one is NaN.
    #[inline(always)]
    pub fn max(a: Self, b: Self) -> Self {
        Self(Vec4::max(Vec4(a.0), Vec4(b.0)).0)
    }

    /// Clamps each component between `min` and `max`.
    #[inline(always)]
    pub fn clamp(v: Self, min: Self, max: Self) -> Self {
        Self::max(Self::min(v, max), min)
    }

    /// `a == b` for each component. W of the result is equal to Z.
    #[inline(always)]
    pub fn equals(a: Self, b: Self) -> UVec4 {
        Vec4::equals(Vec4(a.0), Vec4(b.0))
    }

    /// `a < b` for each component. W of the result is equal to Z.
    #[inline(always)]
    pub fn less(a: Self, b: Self) -> UVec4 {
        Vec4::less(Vec4(a.0), Vec4(b.0))
    }

    /// `a <= b` for each component. W of the result is equal to Z.
    #[inline(always)]
    pub fn less_or_equal(a: Self, b: Self) -> UVec4 {
        Vec4::less_or_equal(Vec4(a.0), Vec4(b.0))
    }

    /// `a > b` for each component. W of the result is equal to Z.
    #[inline(always)]
    pub fn greater(a: Self, b: Self) -> UVec4 {
        Vec4::greater(Vec4(a.0), Vec4(b.0))
    }

    /// `a >= b` for each component. W of the result is equal to Z.
    #[inline(always)]
    pub fn greater_or_equal(a: Self, b: Self) -> UVec4 {
        Vec4::greater_or_equal(Vec4(a.0), Vec4(b.0))
    }

    /// `mul1 * mul2 + add`, rounded twice as in the deterministic mode of C++.
    #[inline(always)]
    pub fn fused_multiply_add(mul1: Self, mul2: Self, add: Self) -> Self {
        mul1 * mul2 + add
    }

    /// Takes each component from `set` where the highest bit of `control` is set, else from `not_set`.
    #[inline(always)]
    pub fn select(not_set: Self, set: Self, control: UVec4) -> Self {
        Vec4::select(Vec4(not_set.0), Vec4(set.0), control).into()
    }

    /// Bitwise or.
    #[inline(always)]
    pub fn or(a: Self, b: Self) -> Self {
        Self(Vec4::or(Vec4(a.0), Vec4(b.0)).0)
    }

    /// Bitwise xor.
    #[inline(always)]
    pub fn xor(a: Self, b: Self) -> Self {
        Self(Vec4::xor(Vec4(a.0), Vec4(b.0)).0)
    }

    /// Bitwise and.
    #[inline(always)]
    pub fn and(a: Self, b: Self) -> Self {
        Self(Vec4::and(Vec4(a.0), Vec4(b.0)).0)
    }

    /// The unit vector with an angle of `theta` to the Z axis, and `phi` the angle in the XY plane from the X axis,
    /// counterclockwise around the Z axis.
    #[inline(always)]
    pub fn unit_spherical(theta: f32, phi: f32) -> Self {
        let (s, c) = Vec4::new(theta, phi, 0.0, 0.0).sin_cos();
        Self::new(s.get_x() * c.get_y(), s.get_x() * s.get_y(), c.get_x())
    }

    /// 1026 vectors that span the surface of a unit sphere. C++ calls it `sUnitSphere`.
    pub fn unit_sphere() -> &'static [Self] {
        static VERTICES: LazyLock<Vec<Vec3>> = LazyLock::new(create_unit_sphere);
        &VERTICES
    }

    /// A random unit vector. `random` returns 32 random bits.
    #[inline(always)]
    pub fn random(mut random: impl FnMut() -> u32) -> Self {
        // See: https://angms.science/doc/RM/randUnitVec.pdf
        let z = -1.0 + 2.0 * random() as f32 / u32::MAX as f32;
        let r = (1.0 - square(z)).sqrt();
        let theta = 2.0 * JPH_PI * random() as f32 / u32::MAX as f32;
        let (s, c) = Vec4::replicate(theta).sin_cos();
        Self::new(r * s.get_x(), r * c.get_x(), z)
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
        self.0[3] = z;
    }

    /// Sets all components.
    #[inline(always)]
    pub fn set(&mut self, x: f32, y: f32, z: f32) {
        *self = Self::new(x, y, z);
    }

    /// Sets a component by index.
    #[inline(always)]
    pub fn set_component(&mut self, coordinate: usize, value: f32) {
        debug_assert!(coordinate < 3);
        self.0[coordinate] = value;
        self.0[3] = self.0[2];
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
    pub fn swizzle<const X: usize, const Y: usize, const Z: usize>(self) -> Self {
        Self(Vec4(self.0).swizzle::<X, Y, Z, Z>().0)
    }

    /// X in all components of a `Vec4`.
    #[inline(always)]
    pub fn splat_x(self) -> Vec4 {
        Vec4([self.0[0], self.0[0], self.0[0], self.0[0]])
    }

    /// Y in all components of a `Vec4`.
    #[inline(always)]
    pub fn splat_y(self) -> Vec4 {
        Vec4([self.0[1], self.0[1], self.0[1], self.0[1]])
    }

    /// Z in all components of a `Vec4`.
    #[inline(always)]
    pub fn splat_z(self) -> Vec4 {
        Vec4([self.0[2], self.0[2], self.0[2], self.0[2]])
    }

    /// The index of the component that has the lowest value.
    #[inline(always)]
    pub fn get_lowest_component_index(self) -> usize {
        let [x, y, z, _] = self.0;
        if x < y {
            if z < x { 2 } else { 0 }
        } else if z < y {
            2
        } else {
            1
        }
    }

    /// The index of the component that has the highest value.
    #[inline(always)]
    pub fn get_highest_component_index(self) -> usize {
        let [x, y, z, _] = self.0;
        if x > y {
            if z > x { 2 } else { 0 }
        } else if z > y {
            2
        } else {
            1
        }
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

    /// The cross product.
    #[inline(always)]
    pub fn cross(self, rhs: Self) -> Self {
        (rhs.swizzle::<1, 2, 0>() * self - self.swizzle::<1, 2, 0>() * rhs).swizzle::<1, 2, 0>()
    }

    /// The cross product. The deterministic mode of C++ does not make it more precise than [`Vec3::cross`].
    #[inline(always)]
    pub fn cross_precise(self, rhs: Self) -> Self {
        self.cross(rhs)
    }

    /// The dot product in all components.
    #[inline(always)]
    pub fn dot_v(self, rhs: Self) -> Self {
        Self::replicate(self.dot(rhs))
    }

    /// The dot product in all components of a `Vec4`.
    #[inline(always)]
    pub fn dot_v4(self, rhs: Self) -> Vec4 {
        Vec4::replicate(self.dot(rhs))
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

    /// The vector divided by its length, or `zero_value` when the squared length is zero or denormal.
    #[inline(always)]
    pub fn normalized_or(self, zero_value: Self) -> Self {
        let len_sq = self.length_sq();
        if len_sq <= f32::MIN_POSITIVE { zero_value } else { self / len_sq.sqrt() }
    }

    /// The components for storage.
    #[inline(always)]
    pub const fn store_float3(self) -> Float3 {
        Float3 { x: self.0[0], y: self.0[1], z: self.0[2] }
    }

    /// Rounds each component towards zero, see [`Vec4::to_int`].
    #[inline(always)]
    pub fn to_int(self) -> UVec4 {
        Vec4(self.0).to_int()
    }

    /// The same bits as integers.
    #[inline(always)]
    pub fn reinterpret_as_int(self) -> UVec4 {
        Vec4(self.0).reinterpret_as_int()
    }

    /// The lowest component.
    #[inline(always)]
    pub fn reduce_min(self) -> f32 {
        sse_min(sse_min(self.0[0], self.0[1]), self.0[2])
    }

    /// The highest component.
    #[inline(always)]
    pub fn reduce_max(self) -> f32 {
        sse_max(sse_max(self.0[0], self.0[1]), self.0[2])
    }

    /// The sum of the components, in the order `(x + y) + (z + 0)`. It is never -0.
    #[inline(always)]
    pub fn reduce_sum(self) -> f32 {
        (self.0[0] + self.0[1]) + (self.0[2] + 0.0)
    }

    /// The square root of each component.
    #[inline(always)]
    pub fn sqrt(self) -> Self {
        Self(self.0.map(f32::sqrt))
    }

    /// A unit vector that is perpendicular to this vector.
    #[inline(always)]
    pub fn get_normalized_perpendicular(self) -> Self {
        let [xx, yy, zz, _] = (self * self).0;
        let neg = -self;
        let perpendicular =
            if xx > yy { Self::new(self.get_z(), 0.0, neg.get_x()) } else { Self::new(0.0, self.get_z(), neg.get_y()) };
        perpendicular / (sse_max(xx, yy) + zz).sqrt()
    }

    /// 1 or -1 for each component, from its sign bit.
    #[inline(always)]
    pub fn get_sign(self) -> Self {
        Self(Vec4(self.0).get_sign().0)
    }

    /// Flips the sign of the components whose parameter is -1. The others must be 1.
    #[inline(always)]
    pub fn flip_sign<const X: i32, const Y: i32, const Z: i32>(self) -> Self {
        Self(Vec4(self.0).flip_sign::<X, Y, Z, Z>().0)
    }

    /// Compresses a unit vector to 32 bits. The precision is around 1.0e-4.
    #[inline(always)]
    pub fn compress_unit_vector(self) -> u32 {
        const SCALE: f32 = MAX_VALUE as f32 / (2.0 * ONE_OVER_SQRT2);

        // Store the sign bit
        let mut v = self;
        let max_element = v.abs().get_highest_component_index();
        let mut value = 0;
        if v[max_element] < 0.0 {
            value = 0x8000_0000;
            v = -v;
        }

        // Store the highest component
        value |= (max_element as u32) << 29;

        // Store the other two components in a compressed format
        let compressed = Self::clamp(
            (v + Self::replicate(ONE_OVER_SQRT2)) * SCALE + Self::replicate(0.5),
            Self::zero(),
            Self::replicate(MAX_VALUE as f32),
        )
        .to_int();
        let compressed = match max_element {
            0 => compressed.swizzle::<1, 2, 2, 2>(),
            1 => compressed.swizzle::<0, 2, 2, 2>(),
            _ => compressed,
        };
        value | compressed.get_x() | (compressed.get_y() << NUM_BITS)
    }

    /// Reverses [`Vec3::compress_unit_vector`].
    #[inline(always)]
    pub fn decompress_unit_vector(value: u32) -> Self {
        const SCALE: f32 = 2.0 * ONE_OVER_SQRT2 / MAX_VALUE as f32;

        // Restore two components
        let restore = |shift: u32| (((value >> shift) & MASK) as i32 - (MAX_VALUE >> 1) as i32) as f32;
        let mut v = Self::new(restore(0), restore(NUM_BITS), 0.0) * SCALE;
        debug_assert!(v.get_z() == 0.0);

        // Restore the highest component
        v.set_z(std_max(1.0 - v.length_sq(), 0.0).sqrt());

        // Extract the sign
        if value & 0x8000_0000 != 0 {
            v = -v;
        }

        // Put the components in place
        match (value >> 29) & 3 {
            0 => v.swizzle::<2, 0, 1>(),
            1 => v.swizzle::<0, 2, 1>(),
            _ => v,
        }
    }
}

// The constants of `compress_unit_vector`
const ONE_OVER_SQRT2: f32 = 0.70710678;
const NUM_BITS: u32 = 14;
const MASK: u32 = (1 << NUM_BITS) - 1;
/// An odd number of values is needed to encode 0.
const MAX_VALUE: u32 = MASK - 1;

fn create_unit_sphere() -> Vec<Vec3> {
    let (x, y, z) = (Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z());
    let mut vertices = vec![x, -x, y, -y, z, -z];
    for z in [z, -z] {
        for y in [y, -y] {
            for x in [x, -x] {
                create_vertices(&mut vertices, x, y, z, 3);
            }
        }
    }
    debug_assert_eq!(vertices.len(), 1026);
    vertices
}

/// Subdivides a triangle `level + 1` times and adds the new vertices.
fn create_vertices(vertices: &mut Vec<Vec3>, dir1: Vec3, dir2: Vec3, dir3: Vec3, level: u32) {
    let center1 = (dir1 + dir2).normalized();
    let center2 = (dir2 + dir3).normalized();
    let center3 = (dir3 + dir1).normalized();
    for center in [center1, center2, center3] {
        if !vertices.iter().any(|v| v.is_close(center, 1.0e-6)) {
            vertices.push(center);
        }
    }
    if level > 0 {
        create_vertices(vertices, dir1, center1, center3, level - 1);
        create_vertices(vertices, center1, center2, center3, level - 1);
        create_vertices(vertices, center1, dir2, center2, level - 1);
        create_vertices(vertices, center3, center2, dir3, level - 1);
    }
}

/// Compares X, Y and Z.
impl PartialEq for Vec3 {
    #[inline(always)]
    fn eq(&self, rhs: &Self) -> bool {
        self.0[..3] == rhs.0[..3]
    }
}

impl Hash for Vec3 {
    fn get_hash(&self) -> u64 {
        hash_combine_args(&self.0[0], &self.0[1..3])
    }
}

/// Drops W.
impl From<Vec4> for Vec3 {
    #[inline(always)]
    fn from(v: Vec4) -> Self {
        Self::new(v.0[0], v.0[1], v.0[2])
    }
}

/// C++ also has `sLoadFloat3Unsafe` for this, which reads one float too many.
impl From<Float3> for Vec3 {
    #[inline(always)]
    fn from(v: Float3) -> Self {
        Self::new(v.x, v.y, v.z)
    }
}

/// Rounds to nearest.
impl From<DVec3> for Vec3 {
    #[inline(always)]
    fn from(v: DVec3) -> Self {
        Self(v.0.map(|v| v as f32))
    }
}

impl Index<usize> for Vec3 {
    type Output = f32;

    #[inline(always)]
    fn index(&self, coordinate: usize) -> &f32 {
        debug_assert!(coordinate < 3);
        &self.0[coordinate]
    }
}

impl fmt::Display for Vec3 {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        let [x, y, z, _] = self.0;
        write!(f, "{x}, {y}, {z}")
    }
}

/// Run by `cargo kani -p rustyjolt-math`.
#[cfg(kani)]
mod proofs {
    use super::*;

    /// The parts of a compressed vector stay in their bits, and the highest component is the stored one.
    #[kani::proof]
    fn vec3_compress_unit_vector() {
        let v = Vec3::new(kani::any(), kani::any(), kani::any());
        kani::assume((0..3).all(|i| v[i].abs() <= 1.0));
        let value = v.compress_unit_vector();
        let highest = (value >> 29 & 3) as usize;
        assert!((0..3).all(|i| v[i].abs() <= v[highest].abs()));
        assert!((value >> 31 != 0) == (v[highest] < 0.0) && value >> 28 & 1 == 0);
        assert!((0..2).all(|i| value >> (i * NUM_BITS) & MASK <= MAX_VALUE));
        kani::cover!(value == 0x8000_0000 | 1 << 29 | MAX_VALUE, "the ends of the range");
    }

    /// All bits have a vector. That it is the right one needs a square root: a test looks at all values of a component.
    #[kani::proof]
    fn vec3_decompress_any_bits() {
        let v = Vec3::decompress_unit_vector(kani::any());
        kani::cover!(v[1] < -0.7);
    }
}
