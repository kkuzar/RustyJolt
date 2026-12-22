// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::aabox4::splat;
use rustyjolt_math::{UVec4, Vec3, Vec4};
use std::array::from_fn;

/// The fraction where the ray hits the triangle, `f32::MAX` without a hit.
///
/// See <http://en.wikipedia.org/wiki/M%C3%B6ller%E2%80%93Trumbore_intersection_algorithm>.
#[inline]
pub fn ray_triangle(origin: Vec3, direction: Vec3, v0: Vec3, v1: Vec3, v2: Vec3) -> f32 {
    let (e1, e2) = (v1 - v0, v2 - v0);
    let p = direction.cross_precise(e2);

    // When the determinant is near zero, the ray is in the plane of the triangle
    let det = e1.dot(p);
    let s = origin - v0;
    let u = s.dot(p) / det;
    if det.abs() < 1.0e-12 || u < 0.0 {
        return f32::MAX;
    }

    let q = s.cross_precise(e1);
    let v = direction.dot(q) / det;
    let t = e2.dot(q) / det;
    if v < 0.0 || u + v > 1.0 || t < 0.0 { f32::MAX } else { t }
}

/// [`ray_triangle`] for 4 triangles. A vertex argument has X, Y and Z of that vertex of all triangles.
#[inline]
pub fn ray_triangle4(origin: Vec3, direction: Vec3, v0: &[Vec4; 3], v1: &[Vec4; 3], v2: &[Vec4; 3]) -> Vec4 {
    let cross = |a: &[Vec4; 3], b: &[Vec4; 3]| {
        [(1, 2), (2, 0), (0, 1)].map(|(i, j)| Vec4::difference_of_products(a[i], b[j], a[j], b[i]))
    };
    let dot = |a: &[Vec4; 3], b: &[Vec4; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

    let e1 = from_fn(|i| v1[i] - v0[i]);
    let e2 = from_fn(|i| v2[i] - v0[i]);
    let d = splat(direction);
    let p = cross(&d, &e2);

    // Make the determinant positive, and 1 when it is near zero
    let det = dot(&e1, &p);
    let det_sign = Vec4::and(det, UVec4::replicate(0x8000_0000).reinterpret_as_float());
    let det = Vec4::xor(det, det_sign);
    let det_near_zero = Vec4::less(det, Vec4::replicate(1.0e-12));
    let det = Vec4::select(det, Vec4::one(), det_near_zero);

    // These are still multiplied with the determinant, so that only one division is needed
    let origin = splat(origin);
    let s = from_fn(|i| origin[i] - v0[i]);
    let u = Vec4::xor(dot(&s, &p), det_sign);
    let q = cross(&s, &e1);
    let v = Vec4::xor(dot(&d, &q), det_sign);
    let t = Vec4::xor(dot(&e2, &q), det_sign);

    let no_hit = [
        Vec4::less(u, Vec4::zero()),
        Vec4::less(v, Vec4::zero()),
        Vec4::greater(u + v, det),
        Vec4::less(t, Vec4::zero()),
    ]
    .into_iter()
    .fold(det_near_zero, UVec4::or);
    Vec4::select(t / det, Vec4::replicate(f32::MAX), no_hit)
}
