// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::AABox;
use rustyjolt_math::{Mat44, UVec4, Vec3, Vec4};

/// A box with any rotation.
#[derive(Clone, Copy, Debug, Default)]
pub struct OrientedBox {
    /// Rotates and moves the box from local space, where it is axis aligned, to world space.
    pub orientation: Mat44,
    /// Half of the size in local space.
    pub half_extents: Vec3,
}

/// X, Y and Z, each in all components.
#[inline]
fn splat(v: Vec3) -> [Vec3; 3] {
    [v.swizzle::<0, 0, 0>(), v.swizzle::<1, 1, 1>(), v.swizzle::<2, 2, 2>()]
}

/// The separating axis test of box A, which is axis aligned with its center in the origin, and box B at `rot`.
///
/// See: Real Time Collision Detection - Christer Ericson, chapter 4.4.1, page 103-105. It tests 3 of the 15 axes at a
/// time.
#[inline(always)]
fn overlaps(rot: Mat44, half_extents_a: Vec3, half_extents_b: Vec3, epsilon: f32) -> bool {
    // Epsilon prevents errors when two edges are parallel, because their cross product is then almost zero
    let abs = |v: Vec3| v.abs() + Vec3::replicate(epsilon);

    // The columns of the rotation are the axes of B
    let [abs_c0, abs_c1, abs_c2] = [rot.get_axis_x(), rot.get_axis_y(), rot.get_axis_z()].map(abs);
    let t = rot.get_translation();
    let [bx, by, bz] = splat(half_extents_b);

    // The axes of A
    let rb = abs_c0 * bx + abs_c1 * by + abs_c2 * bz;
    if Vec3::less(half_extents_a + rb, t.abs()).test_any_xyz_true() {
        return false;
    }

    // The rows of the rotation
    let rot_t = rot.transposed_3x3();
    let [r0, r1, r2] = [rot_t.get_axis_x(), rot_t.get_axis_y(), rot_t.get_axis_z()];
    let [abs_r0, abs_r1, abs_r2] = [r0, r1, r2].map(abs);
    let ([tx, ty, tz], [ax, ay, az]) = (splat(t), splat(half_extents_a));

    // The axes of B
    let ra = abs_r0 * ax + abs_r1 * ay + abs_r2 * az;
    let dist = r0 * tx + r1 * ty + r2 * tz;
    if Vec3::less(ra + half_extents_b, dist.abs()).test_any_xyz_true() {
        return false;
    }

    // The radius of B on the axes Ai x Bj: first for all i per j, then transposed
    let rb_cross = Mat44::new(
        (abs_c2 * by + abs_c1 * bz).into(),
        (abs_c2 * bx + abs_c0 * bz).into(),
        (abs_c1 * bx + abs_c0 * by).into(),
        Vec4::zero(),
    )
    .transposed_3x3();

    // The cross products of X, Y and Z of A with the axes of B
    let x = Vec3::less(abs_r2 * ay + abs_r1 * az + rb_cross.get_axis_x(), (r1 * tz - r2 * ty).abs());
    let y = Vec3::less(abs_r2 * ax + abs_r0 * az + rb_cross.get_axis_y(), (r2 * tx - r0 * tz).abs());
    let z = Vec3::less(abs_r1 * ax + abs_r0 * ay + rb_cross.get_axis_z(), (r0 * ty - r1 * tx).abs());
    !UVec4::or(UVec4::or(x, y), z).test_any_xyz_true()
}

impl OrientedBox {
    /// Creates a box.
    #[inline]
    pub const fn new(orientation: Mat44, half_extents: Vec3) -> Self {
        Self { orientation, half_extents }
    }

    /// Creates a box from an axis aligned box and a matrix with only rotation and translation.
    /// C++: `OrientedBox(Mat44Arg, const AABox &)`.
    #[inline]
    pub fn from_box(orientation: Mat44, b: &AABox) -> Self {
        Self::new(orientation.pre_translated(b.get_center()), b.get_extent())
    }

    /// Tests if two boxes overlap. The default of `epsilon` in C++ is 1.0e-6.
    #[inline(always)]
    pub fn overlaps(&self, b: &Self, epsilon: f32) -> bool {
        let rot = self.orientation.inversed_rotation_translation() * b.orientation;
        overlaps(rot, self.half_extents, b.half_extents, epsilon)
    }

    /// Tests if the box overlaps an axis aligned box. C++: `Overlaps(const AABox &, float)`.
    #[inline(always)]
    pub fn overlaps_box(&self, b: &AABox, epsilon: f32) -> bool {
        // The axis aligned box is A, so that the orientation needs no inverse
        let mut rot = self.orientation;
        rot.set_column4(3, rot.get_column4(3) - Vec4::from_vec3(b.get_center(), 0.0));
        overlaps(rot, b.get_extent(), self.half_extents, epsilon)
    }
}
