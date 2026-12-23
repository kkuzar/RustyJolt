// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The types and functions of HLSL that the shaders of Jolt use, with the bits of the CPU backend of C++.
//! C++: `HLSLToCPP.h` and the headers `Shader*.h`.
//!
//! **Do not use `Vec3`, `Vec4` or `Quat` in a shader.** They add in another order: here a dot product is
//! `(x * x + y * y) + z * z`, without SIMD and without `+ 0.0`. Outside of shaders it is the opposite.

pub use crate::hlsl_jolt::*;

use crate::ShaderType;
use rustyjolt_math::{Quat, Vec3, Vec4, std_max, std_min};
use std::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

macro_rules! vector {
    ($(#[$doc:meta])* $name:ident, $scalar:ident, $words:literal, $alignment:literal, $($c:ident $i:literal),+) => {
        $(#[$doc])*
        #[derive(Clone, Copy, Debug, Default, PartialEq)]
        #[allow(missing_docs)]
        pub struct $name { $(pub $c: $scalar),+ }

        impl $name {
            /// Creates the vector from its components.
            #[inline(always)]
            pub const fn new($($c: $scalar),+) -> Self {
                Self { $($c),+ }
            }
        }

        impl ShaderType for $name {
            const WORDS: usize = $words;
            const ALIGNMENT: usize = $alignment;
            const FITS_CONSTANT_BUFFER: bool = true;

            #[inline(always)]
            fn read(words: &[u32]) -> Self {
                let words = &words[..$words];
                Self { $($c: $scalar::read(&words[$i..])),+ }
            }

            #[inline(always)]
            fn write(self, words: &mut [u32]) {
                let words = &mut words[..$words];
                $(self.$c.write(&mut words[$i..]);)+
            }
        }
    };
}

macro_rules! float_operators {
    ($name:ident, $($c:ident),+) => {
        float_operators!(@each $name, Add add AddAssign add_assign +, $($c),+);
        float_operators!(@each $name, Sub sub SubAssign sub_assign -, $($c),+);
        float_operators!(@each $name, Mul mul MulAssign mul_assign *, $($c),+);
        float_operators!(@each $name, Div div DivAssign div_assign /, $($c),+);
        float_operators!(@scalar $name, Mul mul MulAssign mul_assign *, $($c),+);
        float_operators!(@scalar $name, Div div DivAssign div_assign /, $($c),+);

        impl Mul<$name> for f32 {
            type Output = $name;

            #[inline(always)]
            fn mul(self, v: $name) -> $name {
                v * self
            }
        }

        impl Neg for $name {
            type Output = Self;

            #[inline(always)]
            fn neg(self) -> Self {
                Self { $($c: -self.$c),+ }
            }
        }
    };
    (@each $name:ident, $op:ident $f:ident $assign:ident $g:ident $o:tt, $($c:ident),+) => {
        impl $op for $name {
            type Output = Self;

            #[inline(always)]
            fn $f(self, rhs: Self) -> Self {
                Self { $($c: self.$c $o rhs.$c),+ }
            }
        }

        impl $assign for $name {
            #[inline(always)]
            fn $g(&mut self, rhs: Self) {
                *self = *self $o rhs;
            }
        }
    };
    (@scalar $name:ident, $op:ident $f:ident $assign:ident $g:ident $o:tt, $($c:ident),+) => {
        impl $op<f32> for $name {
            type Output = Self;

            #[inline(always)]
            fn $f(self, rhs: f32) -> Self {
                Self { $($c: self.$c $o rhs),+ }
            }
        }

        impl $assign<f32> for $name {
            #[inline(always)]
            fn $g(&mut self, rhs: f32) {
                *self = *self $o rhs;
            }
        }
    };
}

/// The functions that all float vectors have.
macro_rules! float_functions {
    ($name:ident, $first:ident, $($c:ident),+) => {
        /// `(x * x + y * y) + ...`, from left to right.
        pub fn dot(self, rhs: Self) -> f32 {
            self.$first * rhs.$first $(+ self.$c * rhs.$c)+
        }

        /// The square root of the dot product.
        pub fn length(self) -> f32 {
            self.dot(self).sqrt()
        }

        /// Divides each component by the length.
        pub fn normalize(self) -> Self {
            self / self.length()
        }

        /// `std::min` of each component.
        pub fn min(self, rhs: Self) -> Self {
            Self { $first: std_min(self.$first, rhs.$first), $($c: std_min(self.$c, rhs.$c)),+ }
        }

        /// `std::max` of each component.
        pub fn max(self, rhs: Self) -> Self {
            Self { $first: std_max(self.$first, rhs.$first), $($c: std_max(self.$c, rhs.$c)),+ }
        }
    };
}

vector!(
    /// `float2`
    Float2, f32, 2, 2, x 0, y 1
);
vector!(
    /// `float3`
    Float3, f32, 3, 4, x 0, y 1, z 2
);
vector!(
    /// `float4`, also a quaternion (x, y, z, w) or a plane (normal, constant).
    Float4, f32, 4, 4, x 0, y 1, z 2, w 3
);
vector!(
    /// `uint3`
    UInt3, u32, 3, 4, x 0, y 1, z 2
);
vector!(
    /// `int4`
    Int4, i32, 4, 4, x 0, y 1, z 2, w 3
);

float_operators!(Float2, x, y);
float_operators!(Float3, x, y, z);
float_operators!(Float4, x, y, z, w);

/// The 4 columns of a matrix.
pub type Mat44 = [Float4; 4];

impl Float2 {
    float_functions!(Float2, x, y);
}

impl Float3 {
    float_functions!(Float3, x, y, z);

    /// The cross product: `y * z - z * y` and so on.
    pub fn cross(self, rhs: Self) -> Self {
        Self::new(self.y * rhs.z - self.z * rhs.y, self.z * rhs.x - self.x * rhs.z, self.x * rhs.y - self.y * rhs.x)
    }

    /// (y, z, x)
    pub fn yzx(self) -> Self {
        Self::new(self.y, self.z, self.x)
    }

    /// (z, x, y)
    pub fn zxy(self) -> Self {
        Self::new(self.z, self.x, self.y)
    }

    /// (x, z, y)
    pub fn xzy(self) -> Self {
        Self::new(self.x, self.z, self.y)
    }

    /// Cuts the fractions off. C++: `uint3(v)`, which is undefined for a number that does not fit; here it saturates.
    pub fn to_uint3(self) -> UInt3 {
        UInt3::new(self.x as u32, self.y as u32, self.z as u32)
    }
}

impl Float4 {
    float_functions!(Float4, x, y, z, w);

    /// C++: `float4(v, w)`
    pub fn from_float3(v: Float3, w: f32) -> Self {
        Self::new(v.x, v.y, v.z, w)
    }

    /// The first 3 components.
    pub fn xyz(self) -> Float3 {
        Float3::new(self.x, self.y, self.z)
    }

    /// (y, z, x)
    pub fn yzx(self) -> Float3 {
        Float3::new(self.y, self.z, self.x)
    }

    /// Rounds each component, half away from zero.
    pub fn round(self) -> Self {
        Self::new(self.x.round(), self.y.round(), self.z.round(), self.w.round())
    }

    /// Cuts the fractions off. C++: `int4(v)`, which is undefined for a number that does not fit; here it saturates.
    pub fn to_int4(self) -> Int4 {
        Int4::new(self.x as i32, self.y as i32, self.z as i32, self.w as i32)
    }

    /// The bits of each component. C++: `asint`
    pub fn as_int(self) -> Int4 {
        let [x, y, z, w] = [self.x, self.y, self.z, self.w].map(|c| c.to_bits() as i32);
        Int4::new(x, y, z, w)
    }
}

impl UInt3 {
    /// The minimum of each component.
    pub fn min(self, rhs: Self) -> Self {
        Self::new(std_min(self.x, rhs.x), std_min(self.y, rhs.y), std_min(self.z, rhs.z))
    }

    /// C++: `float3(v)`
    pub fn to_float3(self) -> Float3 {
        Float3::new(self.x as f32, self.y as f32, self.z as f32)
    }
}

impl Int4 {
    /// C++: `float4(v)`
    pub fn to_float4(self) -> Float4 {
        Float4::new(self.x as f32, self.y as f32, self.z as f32, self.w as f32)
    }
}

impl From<Vec3> for Float3 {
    #[inline]
    fn from(v: Vec3) -> Self {
        Self::new(v.get_x(), v.get_y(), v.get_z())
    }
}

impl From<Float3> for Vec3 {
    #[inline]
    fn from(v: Float3) -> Self {
        Self::new(v.x, v.y, v.z)
    }
}

impl From<Vec4> for Float4 {
    #[inline]
    fn from(v: Vec4) -> Self {
        Self::new(v.get_x(), v.get_y(), v.get_z(), v.get_w())
    }
}

impl From<Float4> for Vec4 {
    #[inline]
    fn from(v: Float4) -> Self {
        Self::new(v.x, v.y, v.z, v.w)
    }
}

impl From<Quat> for Float4 {
    #[inline]
    fn from(q: Quat) -> Self {
        q.get_xyzw().into()
    }
}

impl From<Float4> for Quat {
    #[inline]
    fn from(v: Float4) -> Self {
        Self::new(v.x, v.y, v.z, v.w)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn operators() {
        let (a, b) = (Float3::new(1.0, -6.0, 0.0), Float3::new(2.0, 3.0, 4.0));
        assert_eq!(a + b, Float3::new(3.0, -3.0, 4.0));
        assert_eq!(a - b, Float3::new(-1.0, -9.0, -4.0));
        assert_eq!(a * b, Float3::new(2.0, -18.0, 0.0));
        assert_eq!(a / b, Float3::new(0.5, -2.0, 0.0));
        assert_eq!((b * 2.0, 2.0 * b), (Float3::new(4.0, 6.0, 8.0), Float3::new(4.0, 6.0, 8.0)));
        assert_eq!(b / 2.0, Float3::new(1.0, 1.5, 2.0));
        assert!((-a).z.is_sign_negative());

        let mut c = Float4::new(1.0, 2.0, 3.0, 4.0);
        c += Float4::new(1.0, 1.0, 1.0, 0.0);
        c *= 2.0;
        c -= Float4::new(0.0, 0.0, 0.0, 4.0);
        c /= 4.0;
        assert_eq!(c, Float4::new(1.0, 1.5, 2.0, 1.0));
    }

    #[test]
    fn conversions_keep_the_bits() {
        let v = Vec4::new(-0.0, 1.0, 2.0, 3.0);
        let f = Float4::from(v);
        assert_eq!([f.x, f.y, f.z, f.w].map(f32::to_bits), [-0.0_f32, 1.0, 2.0, 3.0].map(f32::to_bits));
        assert_eq!(Vec4::from(f), v);
        assert_eq!(Float4::from(Quat::from(f)), f);
        let f = Float3::from(Vec3::new(-0.0, 1.0, 2.0));
        assert!(f.x.is_sign_negative());
        assert_eq!(Vec3::from(f), Vec3::new(-0.0, 1.0, 2.0));
    }

    #[test]
    fn conversions_that_cpp_does_not_define_saturate() {
        let v = Float4::new(f32::NAN, f32::INFINITY, -3.0e9, -1.5);
        assert_eq!(v.to_int4(), Int4::new(0, i32::MAX, i32::MIN, -1));
        assert_eq!(Float3::new(-2.0, 5.0e9, f32::NAN).to_uint3(), UInt3::new(0, u32::MAX, 0));
    }

    #[test]
    fn words() {
        let mut words = [0; 4];
        Int4::new(1, -1, 2, -2).write(&mut words);
        assert_eq!(words, [1, u32::MAX, 2, u32::MAX - 1]);
        assert_eq!(UInt3::read(&words), UInt3::new(1, u32::MAX, 2));
    }
}
