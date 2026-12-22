// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::{Float2, Vec3, square};

/// `CHECK_APPROX_EQUAL` of `UnitTestFramework.h`.
pub trait Approx {
    fn approx(self, rhs: Self, tolerance: f32) -> bool;
}

impl Approx for f32 {
    fn approx(self, rhs: Self, tolerance: f32) -> bool {
        (rhs - self).abs() <= tolerance
    }
}

impl Approx for Vec3 {
    fn approx(self, rhs: Self, tolerance: f32) -> bool {
        (self - rhs).length() <= tolerance
    }
}

impl Approx for Float2 {
    fn approx(self, rhs: Self, tolerance: f32) -> bool {
        (square(self.x - rhs.x) + square(self.y - rhs.y)).sqrt() <= tolerance
    }
}

/// Asserts that two values are equal with a tolerance, 1.0e-6 if it is not given.
macro_rules! assert_approx {
    ($a:expr, $b:expr $(,)?) => {
        assert_approx!($a, $b, 1.0e-6)
    };
    ($a:expr, $b:expr, $tolerance:expr $(,)?) => {{
        let (a, b) = ($a, $b);
        assert!(a.approx(b, $tolerance), "{a:?} is not close to {b:?}");
    }};
}

pub(crate) use assert_approx;
