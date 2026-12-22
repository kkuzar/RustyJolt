// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::{Float2, square, std_max};

/// An ellipse around the origin. See <https://en.wikipedia.org/wiki/Ellipse>.
#[derive(Clone, Copy, Debug)]
pub struct Ellipse {
    a: f32,
    b: f32,
}

impl Ellipse {
    /// Creates an ellipse with radius `a` along the X axis and `b` along the Y axis.
    pub fn new(a: f32, b: f32) -> Self {
        debug_assert!(a > 0.0 && b > 0.0);
        Self { a, b }
    }

    /// Tests if a point is inside.
    pub fn is_inside(&self, point: Float2) -> bool {
        square(point.x / self.a) + square(point.y / self.b) <= 1.0
    }

    /// The point on the ellipse that is closest to `point`, which must be outside.
    ///
    /// See: Rotation Joint Limits in Quaternion Space by Gino van den Bergen, section 10.1 in Game Engine Gems 3.
    pub fn get_closest_point(&self, point: Float2) -> Float2 {
        let (a_sq, b_sq) = (square(self.a), square(self.b));

        // The closest point is (a^2 x / (t + a^2), b^2 y / (t + b^2)), where t is the root of
        // g(t) = (a x / (t + a^2))^2 + (b y / (t + b^2))^2 - 1. Newton-Raphson finds it. g is convex and decreasing, so
        // from a t with g(t) >= 0 every step comes closer. This start is also near the root for points far away.
        let mut t = std_max(0.0, std_max(self.a * point.x.abs() - a_sq, self.b * point.y.abs() - b_sq));
        let mut iteration = 0;
        loop {
            let (t_plus_a_sq, t_plus_b_sq) = (t + a_sq, t + b_sq);
            let gx_sq = square(self.a * point.x / t_plus_a_sq);
            let gy_sq = square(self.b * point.y / t_plus_b_sq);
            let gt = gx_sq + gy_sq - 1.0;

            // NaN must stop the loop too
            let not_close = gt.abs() >= 1.0e-6;
            if !not_close || iteration >= 100 {
                return Float2::new(a_sq * point.x / t_plus_a_sq, b_sq * point.y / t_plus_b_sq);
            }

            // g'(t) = -2 (a^2 x^2 / (t + a^2)^3 + b^2 y^2 / (t + b^2)^3), written so that it does not overflow
            let gt_accent = -2.0 * (gx_sq / t_plus_a_sq + gy_sq / t_plus_b_sq);
            t -= gt / gt_accent;
            iteration += 1;
        }
    }

    /// The normal at a point on the ellipse. It is not a unit vector.
    pub fn get_normal(&self, point: Float2) -> Float2 {
        Float2::new(point.x / square(self.a), point.y / square(self.b))
    }
}
