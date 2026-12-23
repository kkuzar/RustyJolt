// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{AABox, OrientedBox};
use rustyjolt_math::{UVec4, Vec3, Vec4, lanes, square};
use std::array::from_fn;

/// The bounds of 4 boxes. C++ passes them as 6 `Vec4`.
#[derive(Clone, Copy, Debug)]
pub struct AABox4 {
    /// X, Y and Z of the lowest corners.
    pub min: [Vec4; 3],
    /// X, Y and Z of the highest corners.
    pub max: [Vec4; 3],
}

/// X, Y and Z, each in all components of a `Vec4`.
#[inline(always)]
pub(crate) fn splat(v: Vec3) -> [Vec4; 3] {
    [v.splat_x(), v.splat_y(), v.splat_z()]
}

/// Tests which of the 4 boxes overlap `box1`.
#[inline(always)]
pub fn aabox4_vs_box(box1: &AABox, box2: &AABox4) -> UVec4 {
    let (min, max) = (splat(box1.min), splat(box1.max));
    let [x, y, z] = from_fn(|i| lanes::or(lanes::greater(min[i], box2.max[i]), lanes::greater(box2.min[i], max[i])));
    UVec4::not(lanes::or(lanes::or(x, y), z))
}

/// Scales 4 boxes. A negative scale exchanges min and max.
#[inline(always)]
pub fn aabox4_scale(scale: Vec3, b: &AABox4) -> AABox4 {
    let scale = splat(scale);
    let (p, q): ([_; 3], [_; 3]) = (from_fn(|i| scale[i] * b.min[i]), from_fn(|i| scale[i] * b.max[i]));
    AABox4 { min: from_fn(|i| lanes::min(p[i], q[i])), max: from_fn(|i| lanes::max(p[i], q[i])) }
}

/// Moves each side of 4 boxes outwards.
#[inline(always)]
pub fn aabox4_enlarge_with_extent(extent: Vec3, b: &AABox4) -> AABox4 {
    let extent = splat(extent);
    AABox4 { min: from_fn(|i| b.min[i] - extent[i]), max: from_fn(|i| b.max[i] + extent[i]) }
}

/// Tests which of the 4 boxes contain a point.
#[inline(always)]
pub fn aabox4_vs_point(point: Vec3, b: &AABox4) -> UVec4 {
    let p = splat(point);
    let [x, y, z] =
        from_fn(|i| UVec4::and(Vec4::greater_or_equal(p[i], b.min[i]), Vec4::less_or_equal(p[i], b.max[i])));
    UVec4::and(UVec4::and(x, y), z)
}

/// Tests which of the 4 boxes overlap an oriented box. C++: `AABox4VsBox(const OrientedBox &, ...)`, where
/// `epsilon` is 1.0e-6 by default.
///
/// See: Real Time Collision Detection - Christer Ericson, chapter 4.4.1, page 103-105. A is the axis aligned box.
#[inline(always)]
pub fn aabox4_vs_oriented_box(oriented_box: &OrientedBox, boxes: &AABox4, epsilon: f32) -> UVec4 {
    let m = oriented_box.orientation;

    // The translation of B in the space of A
    let translation = splat(m.get_translation());
    let t: [Vec4; 3] = from_fn(|i| translation[i] - 0.5 * (boxes.min[i] + boxes.max[i]));

    // Epsilon prevents errors when two edges are parallel, because their cross product is then almost zero
    let abs_r: [Vec3; 3] = from_fn(|i| m.get_column3(i).abs() + Vec3::replicate(epsilon));

    let a: [Vec4; 3] = from_fn(|i| 0.5 * (boxes.max[i] - boxes.min[i]));
    let b = splat(oriented_box.half_extents);

    let mut overlaps = UVec4::replicate(!0);
    let mut test = |distance: Vec4, ra: Vec4, rb: Vec4| {
        overlaps = UVec4::and(overlaps, Vec4::less_or_equal(distance.abs(), ra + rb));
    };

    // The axes of A
    for i in 0..3 {
        test(t[i], a[i], b[0] * abs_r[0][i] + b[1] * abs_r[1][i] + b[2] * abs_r[2][i]);
    }

    // The axes of B
    for i in 0..3 {
        let ra = a[0] * abs_r[i][0] + a[1] * abs_r[i][1] + a[2] * abs_r[i][2];
        test(t[0] * m[(0, i)] + t[1] * m[(1, i)] + t[2] * m[(2, i)], ra, b[i]);
    }

    // The cross products of axis i of A and axis j of B
    const OTHERS: [(usize, usize); 3] = [(1, 2), (0, 2), (0, 1)];
    for i in 0..3 {
        for j in 0..3 {
            let ((i1, i2), (j1, j2)) = (OTHERS[i], OTHERS[j]);
            let ra = a[i1] * abs_r[j][i2] + a[i2] * abs_r[j][i1];
            let rb = b[j1] * abs_r[j2][i] + b[j2] * abs_r[j1][i];
            let (p, q) = ((i + 2) % 3, (i + 1) % 3);
            test(t[p] * m[(q, j)] - t[q] * m[(p, j)], ra, rb);
        }
    }
    overlaps
}

/// The squared distance of a point to each of the 4 boxes.
#[inline(always)]
pub fn aabox4_distance_sq_to_point(point: Vec3, b: &AABox4) -> Vec4 {
    let p = splat(point);
    let [x, y, z] = from_fn(|i| square(Vec4::min(Vec4::max(p[i], b.min[i]), b.max[i]) - p[i]));
    x + y + z
}

/// Tests which of the 4 boxes overlap a sphere.
#[inline(always)]
pub fn aabox4_vs_sphere(center: Vec3, radius_sq: f32, b: &AABox4) -> UVec4 {
    Vec4::less_or_equal(aabox4_distance_sq_to_point(center, b), Vec4::replicate(radius_sq))
}
