// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::*;

/// `max` of C++.
pub fn max(a: f64, b: f64) -> f64 {
    if a < b { b } else { a }
}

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

impl Approx for Vec4 {
    fn approx(self, rhs: Self, tolerance: f32) -> bool {
        (self - rhs).length() <= tolerance
    }
}

impl Approx for Mat44 {
    fn approx(self, rhs: Self, tolerance: f32) -> bool {
        self.is_close(rhs, tolerance * tolerance)
    }
}

impl Approx for DMat44 {
    fn approx(self, rhs: Self, tolerance: f32) -> bool {
        self.is_close(rhs, tolerance * tolerance)
    }
}

/// `q` and `-q` are the same rotation.
impl Approx for Quat {
    fn approx(self, rhs: Self, tolerance: f32) -> bool {
        self.is_close(rhs, tolerance * tolerance) || self.is_close(-rhs, tolerance * tolerance)
    }
}

/// Asserts that two values are equal with a tolerance, 1.0e-6 if it is not given.
macro_rules! assert_approx {
    ($a:expr, $b:expr $(,)?) => {
        assert_approx!($a, $b, 1.0e-6)
    };
    ($a:expr, $b:expr, $tolerance:expr $(,)?) => {{
        let (a, b) = ($a, $b);
        assert!(a.approx(b, $tolerance), "{a} is not close to {b}");
    }};
}

pub(crate) use assert_approx;

/// Double precision functions for the accuracy tests, where C++ uses `std::sin` and so on. `clippy.toml` bans those of
/// Rust because each platform rounds them differently. The error of these is below 1.0e-13.
pub mod reference {
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    /// The Taylor series that starts with `term`: the next terms have the factors x^2 / (n (n + 1)), from n = `n`.
    fn series(x: f64, mut term: f64, mut n: f64) -> f64 {
        let mut sum = 0.0;
        while sum + term != sum {
            sum += term;
            term *= -x * x / (n * (n + 1.0));
            n += 2.0;
        }
        sum
    }

    pub fn sin(x: f64) -> f64 {
        let x = x - TAU * (x / TAU).round();
        series(x, x, 2.0)
    }

    pub fn cos(x: f64) -> f64 {
        let x = x - TAU * (x / TAU).round();
        series(x, 1.0, 1.0)
    }

    pub fn tan(x: f64) -> f64 {
        sin(x) / cos(x)
    }

    pub fn atan(mut x: f64) -> f64 {
        // atan(x) = 2 atan(x / (1 + sqrt(1 + x^2))) makes x small
        for _ in 0..4 {
            x /= 1.0 + (1.0 + x * x).sqrt();
        }
        let (mut sum, mut power, mut n) = (0.0, x, 1.0);
        while sum + power / n != sum {
            sum += power / n;
            power *= -x * x;
            n += 2.0;
        }
        16.0 * sum
    }

    pub fn atan2(y: f64, x: f64) -> f64 {
        if x == 0.0 {
            if y == 0.0 { 0.0 } else { FRAC_PI_2.copysign(y) }
        } else if x > 0.0 {
            atan(y / x)
        } else {
            atan(y / x) + PI.copysign(y)
        }
    }

    pub fn asin(x: f64) -> f64 {
        atan2(x, ((1.0 - x) * (1.0 + x)).sqrt())
    }

    pub fn acos(x: f64) -> f64 {
        atan2(((1.0 - x) * (1.0 + x)).sqrt(), x)
    }

    #[test]
    fn known_values() {
        let close = |a: f64, b: f64| assert!((a - b).abs() < 1.0e-13, "{a} {b}");
        close(sin(PI / 6.0), 0.5);
        close(sin(100.0 * PI + 0.25 * PI), 0.5_f64.sqrt());
        close(cos(-99.0 * PI + PI / 3.0), -0.5);
        close(tan(PI / 3.0), 3.0_f64.sqrt());
        close(atan(1.0), PI / 4.0);
        close(atan(-(3.0_f64.sqrt())), -PI / 3.0);
        close(atan2(1.0, -1.0), 0.75 * PI);
        close(atan2(-1.0, -1.0), -0.75 * PI);
        close(asin(-0.5), -PI / 6.0);
        close(acos(-0.5), 2.0 * PI / 3.0);
        close(asin(1.0), PI / 2.0);
        close(acos(-1.0), PI);
    }
}
