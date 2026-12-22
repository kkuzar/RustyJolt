// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{DVec3, Vec3, Vec4};
use std::array::from_fn;
use std::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

macro_rules! vector_vector {
    ($V:ident, $($Op:ident $op:ident $OpAssign:ident $op_assign:ident $sign:tt),*) => {$(
        impl $Op for $V {
            type Output = $V;

            #[inline(always)]
            fn $op(self, rhs: $V) -> $V {
                $V(from_fn(|i| self.0[i] $sign rhs.0[i]))
            }
        }

        impl $OpAssign for $V {
            #[inline(always)]
            fn $op_assign(&mut self, rhs: $V) {
                *self = *self $sign rhs;
            }
        }
    )*};
}

macro_rules! vector_scalar {
    ($V:ident, $S:ident, $($Op:ident $op:ident $OpAssign:ident $op_assign:ident $sign:tt),*) => {$(
        impl $Op<$S> for $V {
            type Output = $V;

            #[inline(always)]
            fn $op(self, rhs: $S) -> $V {
                $V(from_fn(|i| self.0[i] $sign rhs))
            }
        }

        impl $OpAssign<$S> for $V {
            #[inline(always)]
            fn $op_assign(&mut self, rhs: $S) {
                *self = *self $sign rhs;
            }
        }
    )*};
}

macro_rules! vector_operators {
    ($V:ident, $S:ident) => {
        vector_vector!($V, Add add AddAssign add_assign +, Sub sub SubAssign sub_assign -);
        vector_vector!($V, Mul mul MulAssign mul_assign *, Div div DivAssign div_assign /);
        vector_scalar!($V, $S, Mul mul MulAssign mul_assign *, Div div DivAssign div_assign /);

        impl Mul<$V> for $S {
            type Output = $V;

            #[inline(always)]
            fn mul(self, rhs: $V) -> $V {
                $V(from_fn(|i| self * rhs.0[i]))
            }
        }

        /// The result is `0 - v`, so that zero stays positive.
        impl Neg for $V {
            type Output = $V;

            #[inline(always)]
            fn neg(self) -> $V {
                $V(from_fn(|i| 0.0 - self.0[i]))
            }
        }
    };
}

vector_operators!(Vec3, f32);
vector_operators!(Vec4, f32);
vector_operators!(DVec3, f64);
