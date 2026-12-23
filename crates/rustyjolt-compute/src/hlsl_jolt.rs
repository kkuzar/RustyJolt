// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The helper functions of Jolt for shaders: `ShaderMath.h`, `ShaderVec3.h`, `ShaderQuat.h`, `ShaderMat44.h` and
//! `ShaderPlane.h`. A quaternion and a plane are a `Float4`. `JPH_Square` is `rustyjolt_math::square`.

use crate::hlsl::{Float2, Float3, Float4, Mat44};
use rustyjolt_math::{std_max, std_min};

/// `cOneOverSqrt2` of the decompression, with the digits of C++.
const ONE_OVER_SQRT2: f32 = 0.70710678;

/// The point closest to the origin on the line through `a` with direction `ab`. C++: `JPH_GetClosestPointOnLine`
pub fn get_closest_point_on_line(a: Float3, ab: Float3) -> Float3 {
    let v = std_min(std_max(-a.dot(ab) / ab.dot(ab), 0.0), 1.0);
    a + v * ab
}

/// Transforms the point `rhs`. C++: `JPH_Mat44Mul3x4Vec3`
pub fn mat44_mul_3x4_vec3(lhs: &Mat44, rhs: Float3) -> Float3 {
    mat44_mul_3x3_vec3(lhs, rhs) + lhs[3].xyz()
}

/// Transforms the direction `rhs`. C++: `JPH_Mat44Mul3x3Vec3`
pub fn mat44_mul_3x3_vec3(lhs: &Mat44, rhs: Float3) -> Float3 {
    lhs[0].xyz() * rhs.x + lhs[1].xyz() * rhs.y + lhs[2].xyz() * rhs.z
}

/// C++: `JPH_PlaneFromPointAndNormal`
pub fn plane_from_point_and_normal(point: Float3, normal: Float3) -> Float4 {
    Float4::from_float3(normal, -normal.dot(point))
}

/// C++: `JPH_PlaneGetNormal`
pub fn plane_get_normal(plane: Float4) -> Float3 {
    plane.xyz()
}

/// C++: `JPH_PlaneSignedDistance`
pub fn plane_signed_distance(plane: Float4, point: Float3) -> f32 {
    point.dot(plane.xyz()) + plane.w
}

/// Rotates `rhs`. C++: `JPH_QuatMulVec3`
pub fn quat_mul_vec3(lhs: Float4, rhs: Float3) -> Float3 {
    let v_xyz = lhs.xyz();
    let v_yzx = lhs.yzx();
    let q_cross_p = (rhs.yzx() * v_xyz - v_yzx * rhs).yzx();
    let q_cross_q_cross_p = (q_cross_p.yzx() * v_xyz - v_yzx * q_cross_p).yzx();
    let v = lhs.w * q_cross_p + q_cross_q_cross_p;
    rhs + (v + v)
}

/// C++: `JPH_QuatMulQuat`
pub fn quat_mul_quat(lhs: Float4, rhs: Float4) -> Float4 {
    let x = lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y;
    let y = lhs.w * rhs.y - lhs.x * rhs.z + lhs.y * rhs.w + lhs.z * rhs.x;
    let z = lhs.w * rhs.z + lhs.x * rhs.y - lhs.y * rhs.x + lhs.z * rhs.w;
    let w = lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z;
    Float4::new(x, y, z, w)
}

/// The product when the real part of `lhs` is 0. C++: `JPH_QuatImaginaryMulQuat`
pub fn quat_imaginary_mul_quat(lhs: Float3, rhs: Float4) -> Float4 {
    let x = lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y;
    let y = -lhs.x * rhs.z + lhs.y * rhs.w + lhs.z * rhs.x;
    let z = lhs.x * rhs.y - lhs.y * rhs.x + lhs.z * rhs.w;
    let w = -lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z;
    Float4::new(x, y, z, w)
}

/// Rotates (0, 0, 1). C++: `JPH_QuatRotateAxisZ`
pub fn quat_rotate_axis_z(rotation: Float4) -> Float3 {
    (rotation.z + rotation.z) * rotation.xyz()
        + (rotation.w + rotation.w) * Float3::new(rotation.y, -rotation.x, rotation.w)
        - Float3::new(0.0, 0.0, 1.0)
}

/// C++: `JPH_QuatConjugate`
pub fn quat_conjugate(rotation: Float4) -> Float4 {
    Float4::new(-rotation.x, -rotation.y, -rotation.z, rotation.w)
}

/// The inverse of `Quat::compress_unit_quat`. C++: `JPH_QuatDecompress`
pub fn quat_decompress(value: u32) -> Float4 {
    const NUM_BITS: u32 = 9;
    const MASK: u32 = (1 << NUM_BITS) - 1;
    const MAX_VALUE: u32 = MASK - 1; // An odd number of values is needed to encode 0.
    const SCALE: f32 = 2.0 * ONE_OVER_SQRT2 / MAX_VALUE as f32;

    // Restore two components
    let restore = |shift: u32| (((value >> shift) & MASK) as i32 - (MAX_VALUE >> 1) as i32) as f32;
    let v3 = Float3::new(restore(0), restore(NUM_BITS), restore(2 * NUM_BITS)) * SCALE;

    // Restore the highest component
    let mut v = Float4::from_float3(v3, std_max(1.0 - v3.dot(v3), 0.0).sqrt());

    // Extract the sign
    if value & 0x8000_0000 != 0 {
        v = -v;
    }

    // Put the components in place
    match (value >> 29) & 3 {
        0 => Float4::new(v.w, v.x, v.y, v.z),
        1 => Float4::new(v.x, v.w, v.y, v.z),
        2 => Float4::new(v.x, v.y, v.w, v.z),
        _ => v,
    }
}

/// The rotation of a matrix with these columns. C++: `JPH_QuatFromMat33`
pub fn quat_from_mat33(col0: Float3, col1: Float3, col2: Float3) -> Float4 {
    let tr = col0.x + col1.y + col2.z;
    if tr >= 0.0 {
        let s = (tr + 1.0).sqrt();
        let is = 0.5 / s;
        Float4::new((col1.z - col2.y) * is, (col2.x - col0.z) * is, (col0.y - col1.x) * is, 0.5 * s)
    } else if col0.x > col1.y && col0.x > col2.z {
        let s = (col0.x - (col1.y + col2.z) + 1.0).sqrt();
        let is = 0.5 / s;
        Float4::new(0.5 * s, (col1.x + col0.y) * is, (col0.z + col2.x) * is, (col1.z - col2.y) * is)
    } else if col1.y > col2.z {
        let s = (col1.y - (col2.z + col0.x) + 1.0).sqrt();
        let is = 0.5 / s;
        Float4::new((col1.x + col0.y) * is, 0.5 * s, (col2.y + col1.z) * is, (col2.x - col0.z) * is)
    } else {
        let s = (col2.z - (col0.x + col1.y) + 1.0).sqrt();
        let is = 0.5 / s;
        Float4::new((col0.z + col2.x) * is, (col2.y + col1.z) * is, 0.5 * s, (col0.y - col1.x) * is)
    }
}

/// The inverse of `Vec3::compress_unit_vector`. C++: `JPH_Vec3DecompressUnit`
pub fn vec3_decompress_unit(value: u32) -> Float3 {
    const NUM_BITS: u32 = 14;
    const MASK: u32 = (1 << NUM_BITS) - 1;
    const MAX_VALUE: u32 = MASK - 1; // An odd number of values is needed to encode 0.
    const SCALE: f32 = 2.0 * ONE_OVER_SQRT2 / MAX_VALUE as f32;

    // Restore two components
    let restore = |shift: u32| (((value >> shift) & MASK) as i32 - (MAX_VALUE >> 1) as i32) as f32;
    let v2 = Float2::new(restore(0), restore(NUM_BITS)) * SCALE;

    // Restore the highest component
    let mut v = Float3::new(v2.x, v2.y, std_max(1.0 - v2.dot(v2), 0.0).sqrt());

    // Extract the sign
    if value & 0x8000_0000 != 0 {
        v = -v;
    }

    // Put the components in place
    match (value >> 29) & 3 {
        0 => v.zxy(),
        1 => v.xzy(),
        _ => v,
    }
}
