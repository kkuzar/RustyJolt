// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{AABox, AABox4, aabox4::splat};
use rustyjolt_math::{UVec4, Vec3, Vec4, lanes};
use std::array::from_fn;

/// The inverse of the direction of a ray, for the tests with boxes.
#[derive(Clone, Copy, Debug)]
pub struct RayInvDirection {
    /// 1 / direction, or 1 where the ray is parallel.
    pub inv_direction: Vec3,
    /// For each component if the ray does not move along that axis.
    pub is_parallel: UVec4,
}

impl RayInvDirection {
    /// Calculates the inverse of `direction`.
    #[inline(always)]
    pub fn new(direction: Vec3) -> Self {
        let is_parallel = Vec3::less_or_equal(direction.abs(), Vec3::replicate(1.0e-20));
        Self { inv_direction: Vec3::select(direction, Vec3::one(), is_parallel).reciprocal(), is_parallel }
    }
}

/// The fractions where the ray enters and leaves the box, and if there is no hit.
#[inline(always)]
fn intersect(origin: Vec3, inv_direction: &RayInvDirection, bounds: &AABox) -> (Vec3, Vec3, UVec4) {
    let RayInvDirection { inv_direction, is_parallel } = *inv_direction;
    let t1 = (bounds.min - origin) * inv_direction;
    let t2 = (bounds.max - origin) * inv_direction;

    // Axes that are parallel to the ray do not limit the fractions
    let t_min = Vec3::select(Vec3::min(t1, t2), Vec3::replicate(-f32::MAX), is_parallel);
    let t_max = Vec3::select(Vec3::max(t1, t2), Vec3::replicate(f32::MAX), is_parallel);

    // The maximum of t_min and the minimum of t_max
    let t_min = Vec3::max(t_min, t_min.swizzle::<1, 2, 0>());
    let t_min = Vec3::max(t_min, t_min.swizzle::<2, 0, 1>());
    let t_max = Vec3::min(t_max, t_max.swizzle::<1, 2, 0>());
    let t_max = Vec3::min(t_max, t_max.swizzle::<2, 0, 1>());

    // For a parallel axis the origin must be between the sides
    let outside = UVec4::or(Vec3::less(origin, bounds.min), Vec3::greater(origin, bounds.max));
    let no_hit = UVec4::or(Vec3::greater(t_min, t_max), Vec3::less(t_max, Vec3::zero()));
    (t_min, t_max, UVec4::or(no_hit, UVec4::and(is_parallel, outside)))
}

/// The fraction where the ray enters the box, `f32::MAX` without a hit. It is negative when the ray starts in the box.
#[inline(always)]
pub fn ray_aabox(origin: Vec3, inv_direction: &RayInvDirection, bounds: &AABox) -> f32 {
    ray_aabox_min_max(origin, inv_direction, bounds).0
}

/// The fractions where the ray enters and leaves the box, (`f32::MAX`, `-f32::MAX`) without a hit. The first one is
/// negative when the ray starts in the box. C++: `RayAABox` with `outMin` and `outMax`.
#[inline(always)]
pub fn ray_aabox_min_max(origin: Vec3, inv_direction: &RayInvDirection, bounds: &AABox) -> (f32, f32) {
    let (t_min, t_max, no_hit) = intersect(origin, inv_direction, bounds);
    if no_hit.test_any_xyz_true() { (f32::MAX, -f32::MAX) } else { (t_min.get_x(), t_max.get_x()) }
}

/// Tests if the ray hits the box at a fraction of at most `closest`.
#[inline(always)]
pub fn ray_aabox_hits(origin: Vec3, inv_direction: &RayInvDirection, bounds: &AABox, closest: f32) -> bool {
    let (t_min, _, no_hit) = intersect(origin, inv_direction, bounds);
    !UVec4::or(no_hit, Vec3::greater(t_min, Vec3::replicate(closest))).test_any_xyz_true()
}

/// Tests if the ray hits the box, with separating axes. C++: `RayAABoxHits` without `inClosest`.
/// See <http://www.codercorner.com/RayAABB.cpp>.
#[inline(always)]
pub fn ray_aabox_hits_direction(origin: Vec3, direction: Vec3, bounds: &AABox) -> bool {
    let extents = bounds.max - bounds.min;
    let diff = 2.0 * origin - bounds.min - bounds.max;
    let away = UVec4::and(Vec3::greater(diff.abs(), extents), Vec3::greater_or_equal(diff * direction, Vec3::zero()));

    let abs_dir = direction.abs();
    let cross = direction * diff.swizzle::<1, 2, 0>() - direction.swizzle::<1, 2, 0>() * diff;
    let limit = extents.swizzle::<0, 1, 0>() * abs_dir.swizzle::<1, 2, 2>()
        + extents.swizzle::<1, 2, 2>() * abs_dir.swizzle::<0, 1, 0>();
    !UVec4::or(away, Vec3::greater(cross.abs(), limit)).test_any_xyz_true()
}

/// The fraction where the ray enters each of the 4 boxes, `f32::MAX` without a hit or for a box that is not valid. It is
/// negative when the ray starts in the box.
#[inline(always)]
pub fn ray_aabox4(origin: Vec3, inv_direction: &RayInvDirection, bounds: &AABox4) -> Vec4 {
    if inv_direction.is_parallel.test_any_xyz_true() {
        intersect4::<true>(origin, inv_direction, bounds)
    } else {
        intersect4::<false>(origin, inv_direction, bounds)
    }
}

/// `PARALLEL` tells if the ray is parallel to an axis. C++ always does those tests, with the same result.
#[inline(always)]
fn intersect4<const PARALLEL: bool>(origin: Vec3, inv_direction: &RayInvDirection, bounds: &AABox4) -> Vec4 {
    let AABox4 { min, max } = bounds;
    let (origin, inv) = (splat(origin), splat(inv_direction.inv_direction));
    let p = inv_direction.is_parallel;
    let parallel = [p.splat_x(), p.splat_y(), p.splat_z()];
    let select =
        |v: Vec4, set: f32, i: usize| if PARALLEL { Vec4::select(v, Vec4::replicate(set), parallel[i]) } else { v };

    let t1: [Vec4; 3] = from_fn(|i| (min[i] - origin[i]) * inv[i]);
    let t2: [Vec4; 3] = from_fn(|i| (max[i] - origin[i]) * inv[i]);
    let [x, y, z] = from_fn(|i| select(lanes::min(t1[i], t2[i]), -f32::MAX, i));
    let t_min = lanes::max(lanes::max(x, y), z);
    let [x, y, z] = from_fn(|i| select(lanes::max(t1[i], t2[i]), f32::MAX, i));
    let t_max = lanes::min(lanes::min(x, y), z);

    let mut no_hit = lanes::or(lanes::greater(t_min, t_max), lanes::less(t_max, Vec4::zero()));
    for i in 0..3 {
        no_hit = lanes::or(no_hit, lanes::greater(min[i], max[i]));
        if PARALLEL {
            let outside = lanes::or(lanes::less(origin[i], min[i]), lanes::greater(origin[i], max[i]));
            no_hit = lanes::or(no_hit, UVec4::and(parallel[i], outside));
        }
    }
    Vec4::select(t_min, Vec4::replicate(f32::MAX), no_hit)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustyjolt_testkit::Random;

    /// The tests for parallel axes change nothing when no axis is parallel, also for zeros, infinity and NaN.
    #[test]
    fn without_parallel_tests() {
        const MAX: f32 = f32::MAX;
        const INF: f32 = f32::INFINITY;
        const SPECIAL: [f32; 14] =
            [0.0, -0.0, 1.0, -1.0, 0.5, 2.0e-20, 1.0e-20, -1.0e-20, 1.0e-38, MAX, -MAX, INF, -INF, f32::NAN];
        let mut random = Random::default();
        let mut value = || match random.bits() as usize % 42 {
            i if i < 14 => SPECIAL[i],
            _ => random.range(-10.0, 10.0),
        };
        let mut used = 0;
        for _ in 0..200_000 {
            let mut v3 = || Vec3::new(value(), value(), value());
            let (origin, inv) = (v3(), RayInvDirection::new(v3()));
            let mut v4 = || Vec4::new(value(), value(), value(), value());
            let bounds = AABox4 { min: [v4(), v4(), v4()], max: [v4(), v4(), v4()] };
            if !inv.is_parallel.test_any_xyz_true() {
                used += 1;
                let bits = |v: Vec4| [0, 1, 2, 3].map(|i| if v[i].is_nan() { 1 } else { v[i].to_bits() });
                let expected = bits(intersect4::<true>(origin, &inv, &bounds));
                assert_eq!(bits(intersect4::<false>(origin, &inv, &bounds)), expected);
            }
        }
        assert!(used > 50_000, "{used}");
    }

    /// The sign of a zero depends on the order of the axes, because `_mm_max_ps` returns its second argument.
    #[test]
    fn zeros() {
        for signs in 0..8 {
            let s = [0, 1, 2].map(|i| if signs >> i & 1 == 0 { 1.0 } else { -1.0 });
            let direction = Vec3::new(s[0], s[1], s[2]);
            // The origin is a corner of the box and the ray goes into the box
            let b = AABox::from_two_points(Vec3::zero(), direction);
            let inv = RayInvDirection::new(direction);
            let bounds = AABox4 { min: splat(b.min), max: splat(b.max) };
            let t = ray_aabox4(Vec3::zero(), &inv, &bounds);
            assert_eq!([t[0].to_bits(), t[3].to_bits()], [(0.0 * s[2]).to_bits(); 2]);
            assert_eq!(ray_aabox(Vec3::zero(), &inv, &b).to_bits(), (0.0 * s[0]).to_bits());
        }
    }

    #[test]
    fn empty_boxes() {
        let b = AABox::default();
        let bounds = AABox4 { min: splat(b.min), max: splat(b.max) };
        for direction in [Vec3::axis_x(), Vec3::one(), -Vec3::one(), Vec3::zero()] {
            assert_eq!(ray_aabox4(Vec3::zero(), &RayInvDirection::new(direction), &bounds), Vec4::replicate(f32::MAX));
        }
    }
}
