// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{binary_state, rtti};
use rustyjolt_core::quick_sort;
use rustyjolt_math::{clamp, std_max, std_min};

/// A set of points (x, y) that form a linear curve.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LinearCurve {
    /// The points, in ascending order of x.
    pub points: Vec<LinearCurvePoint>,
}

/// A point of a [`LinearCurve`]. C++ calls it `LinearCurve::Point`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[allow(missing_docs)]
pub struct LinearCurvePoint {
    pub x: f32,
    pub y: f32,
}

binary_state!(LinearCurvePoint { x, y });
binary_state!(LinearCurve { points });
rtti!(LinearCurvePoint, "LinearCurve::Point" { "mX": x, "mY": y });
rtti!(LinearCurve, "LinearCurve" { "mPoints": points });

impl LinearCurve {
    /// Adds a point at the end. Call [`sort`](Self::sort) after the last one if they are not in ascending order of x.
    pub fn add_point(&mut self, x: f32, y: f32) {
        self.points.push(LinearCurvePoint { x, y });
    }

    /// Sorts the points in ascending order of x.
    pub fn sort(&mut self) {
        quick_sort(&mut self.points, |a, b| a.x < b.x);
    }

    /// The interpolated y for `x`: 0 without points, and the y of the nearest point outside the range of the points.
    pub fn get_value(&self, x: f32) -> f32 {
        // `std::lower_bound`. For points that are not sorted, `partition_point` can find another one
        let (mut next, mut count) = (0, self.points.len());
        while count > 0 {
            let half = count / 2;
            if self.points[next + half].x < x {
                next += half + 1;
                count -= half + 1;
            } else {
                count = half;
            }
        }
        match (next.checked_sub(1).map(|previous| self.points[previous]), self.points.get(next)) {
            (None, None) => 0.0,
            (None, Some(point)) => point.y,
            (Some(point), None) => point.y,
            (Some(p1), Some(p2)) => {
                let y = p1.y + (x - p1.x) * (p2.y - p1.y) / (p2.x - p1.x);
                // Round off can place the value outside the range of the two points, for example below 0
                clamp(y, std_min(p1.y, p2.y), std_max(p1.y, p2.y))
            }
        }
    }
}
