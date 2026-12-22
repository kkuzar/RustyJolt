// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Properties of a scale vector. C++: the namespace `ScaleHelpers`.

use rustyjolt_math::*;

/// `cDefaultConvexRadius` of `PhysicsSettings.h`.
const DEFAULT_CONVEX_RADIUS: f32 = 0.05;

/// The smallest valid scale, to prevent a division by zero.
pub const MIN_SCALE: f32 = 1.0e-6;

/// The tolerance to test if components of a scale are the same.
pub const SCALE_TOLERANCE_SQ: f32 = 1.0e-8;

/// Tests if a scale is the identity.
#[inline]
pub fn is_not_scaled(scale: Vec3) -> bool {
    scale.is_close(Vec3::one(), SCALE_TOLERANCE_SQ)
}

/// Tests if a scale is uniform.
#[inline]
pub fn is_uniform_scale(scale: Vec3) -> bool {
    scale.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X>().is_close(scale, SCALE_TOLERANCE_SQ)
}

/// Tests if a scale is uniform in XZ.
#[inline]
pub fn is_uniform_scale_xz(scale: Vec3) -> bool {
    scale.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X>().is_close(scale, SCALE_TOLERANCE_SQ)
}

/// Scales the convex radius of an object. The result is at most the default convex radius.
#[inline]
pub fn scale_convex_radius(convex_radius: f32, scale: Vec3) -> f32 {
    std_min(convex_radius * scale.abs().reduce_min(), DEFAULT_CONVEX_RADIUS)
}

/// Tests if a scale turns an object inside out, so that all normals and windings must flip.
#[inline]
pub fn is_inside_out(scale: Vec3) -> bool {
    (Vec3::less(scale, Vec3::zero()).get_trues() & 0x7).count_ones() & 1 != 0
}

/// Tests if the size of a component is below [`MIN_SCALE`].
#[inline]
pub fn is_zero_scale(scale: Vec3) -> bool {
    Vec3::less(scale.abs(), Vec3::replicate(MIN_SCALE)).test_any_xyz_true()
}

/// Makes the size of each component at least [`MIN_SCALE`].
#[inline]
pub fn make_non_zero_scale(scale: Vec3) -> Vec3 {
    scale.get_sign() * Vec3::max(scale.abs(), Vec3::replicate(MIN_SCALE))
}

/// The average of a scale, for a shape that needs a uniform scale.
#[inline]
pub fn make_uniform_scale(scale: Vec3) -> Vec3 {
    Vec3::replicate((scale.get_x() + scale.get_y() + scale.get_z()) / 3.0)
}

/// Averages a scale in XZ, for a shape that needs a uniform scale in the XZ plane.
#[inline]
pub fn make_uniform_scale_xz(scale: Vec3) -> Vec3 {
    0.5 * (scale + scale.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X>())
}

/// The scale of the parent in the space of a child with this rotation: `rotation^T * scale(scale) * rotation`.
#[inline]
fn child_scale(rotation: Quat, scale: Vec3) -> Mat44 {
    let r = Mat44::rotation(rotation);
    r.multiply_3x3_left_transposed(r.post_scaled(scale))
}

/// Tests if a scale in the space of the parent is also a scale for a child with this rotation, without shear.
pub fn can_scale_be_rotated(rotation: Quat, scale: Vec3) -> bool {
    // All elements outside the diagonal must be almost zero
    let child_scale = child_scale(rotation, scale);
    let epsilon = Vec4::replicate(1.0e-6);
    let is_small = |column, diagonal| {
        Vec4::less(Vec4::select(child_scale.get_column4(column), Vec4::zero(), diagonal).abs(), epsilon)
    };
    let c0 = is_small(0, UVec4::new(0xffff_ffff, 0, 0, 0));
    let c1 = is_small(1, UVec4::new(0, 0xffff_ffff, 0, 0));
    let c2 = is_small(2, UVec4::new(0, 0, 0xffff_ffff, 0));
    UVec4::and(UVec4::and(c0, c1), c2).test_all_true()
}

/// The scale for a child with this rotation, from a scale in the space of the parent.
pub fn rotate_scale(rotation: Quat, scale: Vec3) -> Vec3 {
    child_scale(rotation, scale).get_diagonal3()
}
