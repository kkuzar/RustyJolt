// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The helper functions of Jolt for shaders: `ShaderMath.h`, `ShaderVec3.h`, `ShaderQuat.h`, `ShaderMat44.h` and
//! `ShaderPlane.h`. A quaternion and a plane are a `Float4`. `JPH_Square` is `rustyjolt_math::square`.

#![expect(unused_variables)]

use crate::hlsl::{Float3, Float4, Mat44};

/// The point closest to the origin on the line through `a` with direction `ab`. C++: `JPH_GetClosestPointOnLine`
pub fn get_closest_point_on_line(a: Float3, ab: Float3) -> Float3 {
    todo!()
}

/// Transforms the point `rhs`. C++: `JPH_Mat44Mul3x4Vec3`
pub fn mat44_mul_3x4_vec3(lhs: &Mat44, rhs: Float3) -> Float3 {
    todo!()
}

/// Transforms the direction `rhs`. C++: `JPH_Mat44Mul3x3Vec3`
pub fn mat44_mul_3x3_vec3(lhs: &Mat44, rhs: Float3) -> Float3 {
    todo!()
}

/// C++: `JPH_PlaneFromPointAndNormal`
pub fn plane_from_point_and_normal(point: Float3, normal: Float3) -> Float4 {
    todo!()
}

/// C++: `JPH_PlaneGetNormal`
pub fn plane_get_normal(plane: Float4) -> Float3 {
    todo!()
}

/// C++: `JPH_PlaneSignedDistance`
pub fn plane_signed_distance(plane: Float4, point: Float3) -> f32 {
    todo!()
}

/// Rotates `rhs`. C++: `JPH_QuatMulVec3`
pub fn quat_mul_vec3(lhs: Float4, rhs: Float3) -> Float3 {
    todo!()
}

/// C++: `JPH_QuatMulQuat`
pub fn quat_mul_quat(lhs: Float4, rhs: Float4) -> Float4 {
    todo!()
}

/// The product when the real part of `lhs` is 0. C++: `JPH_QuatImaginaryMulQuat`
pub fn quat_imaginary_mul_quat(lhs: Float3, rhs: Float4) -> Float4 {
    todo!()
}

/// Rotates (0, 0, 1). C++: `JPH_QuatRotateAxisZ`
pub fn quat_rotate_axis_z(rotation: Float4) -> Float3 {
    todo!()
}

/// C++: `JPH_QuatConjugate`
pub fn quat_conjugate(rotation: Float4) -> Float4 {
    todo!()
}

/// The inverse of `Quat::compress_unit_quat`. C++: `JPH_QuatDecompress`
pub fn quat_decompress(value: u32) -> Float4 {
    todo!()
}

/// The rotation of a matrix with these columns. C++: `JPH_QuatFromMat33`
pub fn quat_from_mat33(col0: Float3, col1: Float3, col2: Float3) -> Float4 {
    todo!()
}

/// The inverse of `Vec3::compress_unit_vector`. C++: `JPH_Vec3DecompressUnit`
pub fn vec3_decompress_unit(value: u32) -> Float3 {
    todo!()
}
