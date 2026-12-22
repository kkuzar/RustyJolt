// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::*;
use rustyjolt_math::*;

// CPP: Mat44Tests::TestMat44Zero
#[test]
fn test_mat44_zero() {
    let zero = Mat44::zero();
    for row in 0..4 {
        for col in 0..4 {
            assert_eq!(zero[(row, col)], 0.0);
        }
    }
}

// CPP: Mat44Tests::TestMat44Column
#[test]
fn test_mat44_column() {
    let mut mat = Mat44::zero();
    mat.set_column4(0, Vec4::new(1.0, 2.0, 3.0, 4.0));
    assert_eq!(mat.get_column4(0), Vec4::new(1.0, 2.0, 3.0, 4.0));
    mat.set_column3(0, Vec3::new(5.0, 6.0, 7.0));
    assert_eq!(mat.get_column3(0), Vec3::new(5.0, 6.0, 7.0));
    assert_eq!(mat.get_column4(0), Vec4::new(5.0, 6.0, 7.0, 0.0));

    mat.set_axis_x(Vec3::new(8.0, 9.0, 10.0));
    mat.set_axis_y(Vec3::new(11.0, 12.0, 13.0));
    mat.set_axis_z(Vec3::new(14.0, 15.0, 16.0));
    mat.set_translation(Vec3::new(17.0, 18.0, 19.0));
    assert_eq!(mat.get_axis_x(), Vec3::new(8.0, 9.0, 10.0));
    assert_eq!(mat.get_axis_y(), Vec3::new(11.0, 12.0, 13.0));
    assert_eq!(mat.get_axis_z(), Vec3::new(14.0, 15.0, 16.0));
    assert_eq!(mat.get_translation(), Vec3::new(17.0, 18.0, 19.0));

    mat.set_diagonal3(Vec3::new(20.0, 21.0, 22.0));
    assert_eq!(mat.get_diagonal3(), Vec3::new(20.0, 21.0, 22.0));
    assert_eq!(mat.get_axis_x(), Vec3::new(20.0, 9.0, 10.0));
    assert_eq!(mat.get_axis_y(), Vec3::new(11.0, 21.0, 13.0));
    assert_eq!(mat.get_axis_z(), Vec3::new(14.0, 15.0, 22.0));

    mat.set_diagonal4(Vec4::new(23.0, 24.0, 25.0, 26.0));
    assert_eq!(mat.get_diagonal4(), Vec4::new(23.0, 24.0, 25.0, 26.0));
    assert_eq!(mat.get_axis_x(), Vec3::new(23.0, 9.0, 10.0));
    assert_eq!(mat.get_axis_y(), Vec3::new(11.0, 24.0, 13.0));
    assert_eq!(mat.get_axis_z(), Vec3::new(14.0, 15.0, 25.0));
    assert_eq!(mat.get_column4(3), Vec4::new(17.0, 18.0, 19.0, 26.0));
}

// CPP: Mat44Tests::TestMat44NaN
#[test]
fn test_mat44_nan() {
    let nan = Mat44::nan();
    for row in 0..4 {
        for col in 0..4 {
            assert!(nan[(row, col)].is_nan());
        }
    }
}

// CPP: Mat44Tests::TestMat44Identity
#[test]
fn test_mat44_identity() {
    let identity = Mat44::identity();
    for row in 0..4 {
        for col in 0..4 {
            assert_eq!(identity[(row, col)], if row == col { 1.0 } else { 0.0 });
        }
    }
}

// CPP: Mat44Tests::TestMat44Construct
#[test]
fn test_mat44_construct() {
    let mut mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );

    assert_eq!(mat[(0, 0)], 1.0);
    assert_eq!(mat[(1, 0)], 2.0);
    assert_eq!(mat[(2, 0)], 3.0);
    assert_eq!(mat[(3, 0)], 4.0);

    assert_eq!(mat[(0, 1)], 5.0);
    assert_eq!(mat[(1, 1)], 6.0);
    assert_eq!(mat[(2, 1)], 7.0);
    assert_eq!(mat[(3, 1)], 8.0);

    assert_eq!(mat[(0, 2)], 9.0);
    assert_eq!(mat[(1, 2)], 10.0);
    assert_eq!(mat[(2, 2)], 11.0);
    assert_eq!(mat[(3, 2)], 12.0);

    assert_eq!(mat[(0, 3)], 13.0);
    assert_eq!(mat[(1, 3)], 14.0);
    assert_eq!(mat[(2, 3)], 15.0);
    assert_eq!(mat[(3, 3)], 16.0);

    let mat2 = mat;

    assert_eq!(mat2[(0, 0)], 1.0);
    assert_eq!(mat2[(1, 0)], 2.0);
    assert_eq!(mat2[(2, 0)], 3.0);
    assert_eq!(mat2[(3, 0)], 4.0);

    assert_eq!(mat2[(0, 1)], 5.0);
    assert_eq!(mat2[(1, 1)], 6.0);
    assert_eq!(mat2[(2, 1)], 7.0);
    assert_eq!(mat2[(3, 1)], 8.0);

    assert_eq!(mat2[(0, 2)], 9.0);
    assert_eq!(mat2[(1, 2)], 10.0);
    assert_eq!(mat2[(2, 2)], 11.0);
    assert_eq!(mat2[(3, 2)], 12.0);

    assert_eq!(mat2[(0, 3)], 13.0);
    assert_eq!(mat2[(1, 3)], 14.0);
    assert_eq!(mat2[(2, 3)], 15.0);
    assert_eq!(mat2[(3, 3)], 16.0);

    // Check equal
    assert_eq!(mat, mat2);
    assert!(!(mat != mat2));

    // Make unequal
    mat[(3, 3)] = 1.0;

    // Check non-equal
    assert!(!(mat == mat2));
    assert_ne!(mat, mat2);
}

// CPP: Mat44Tests::TestMat44IsClose
#[test]
fn test_mat44_is_close() {
    let mat = Mat44::identity();
    let mut mat2 = mat;

    assert!(mat.is_close(mat2, square(0.1)));

    mat2[(0, 1)] = 0.09;
    assert!(mat.is_close(mat2, square(0.1)));

    mat2[(0, 1)] = 0.11;
    assert!(!mat.is_close(mat2, square(0.1)));
}

// CPP: Mat44Tests::TestMat44Translation
#[test]
fn test_mat44_translation() {
    assert_eq!(
        Mat44::translation(Vec3::new(2.0, 3.0, 4.0)),
        Mat44::new(
            Vec4::new(1.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 1.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 1.0, 0.0),
            Vec4::new(2.0, 3.0, 4.0, 1.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44Scale
#[test]
fn test_mat44_scale() {
    assert_eq!(
        Mat44::scale_uniform(2.0),
        Mat44::new(
            Vec4::new(2.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 2.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 2.0, 0.0),
            Vec4::new(0.0, 0.0, 0.0, 1.0)
        )
    );
    assert_eq!(
        Mat44::scale(Vec3::new(2.0, 3.0, 4.0)),
        Mat44::new(
            Vec4::new(2.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 3.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 4.0, 0.0),
            Vec4::new(0.0, 0.0, 0.0, 1.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44Rotation
#[test]
fn test_mat44_rotation() {
    let mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 0.0),
        Vec4::new(5.0, 6.0, 7.0, 0.0),
        Vec4::new(9.0, 10.0, 11.0, 0.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    assert_eq!(
        mat.get_rotation(),
        Mat44::new(
            Vec4::new(1.0, 2.0, 3.0, 0.0),
            Vec4::new(5.0, 6.0, 7.0, 0.0),
            Vec4::new(9.0, 10.0, 11.0, 0.0),
            Vec4::new(0.0, 0.0, 0.0, 1.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44SetRotation
#[test]
fn test_mat44_set_rotation() {
    let mut mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    let mat2 = Mat44::new(
        Vec4::new(17.0, 18.0, 19.0, 20.0),
        Vec4::new(21.0, 22.0, 23.0, 24.0),
        Vec4::new(25.0, 26.0, 27.0, 28.0),
        Vec4::new(29.0, 30.0, 31.0, 32.0),
    );

    mat.set_rotation(mat2);
    assert_eq!(
        mat,
        Mat44::new(
            Vec4::new(17.0, 18.0, 19.0, 20.0),
            Vec4::new(21.0, 22.0, 23.0, 24.0),
            Vec4::new(25.0, 26.0, 27.0, 28.0),
            Vec4::new(13.0, 14.0, 15.0, 16.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44RotationSafe
#[test]
fn test_mat44_rotation_safe() {
    let mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    assert_eq!(
        mat.get_rotation_safe(),
        Mat44::new(
            Vec4::new(1.0, 2.0, 3.0, 0.0),
            Vec4::new(5.0, 6.0, 7.0, 0.0),
            Vec4::new(9.0, 10.0, 11.0, 0.0),
            Vec4::new(0.0, 0.0, 0.0, 1.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44LoadStore
#[test]
fn test_mat44_load_store() {
    let mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    let storage = mat.store_float4x4();
    assert_eq!(storage[0], Float4::new(1.0, 2.0, 3.0, 4.0));
    assert_eq!(storage[1], Float4::new(5.0, 6.0, 7.0, 8.0));
    assert_eq!(storage[2], Float4::new(9.0, 10.0, 11.0, 12.0));
    assert_eq!(storage[3], Float4::new(13.0, 14.0, 15.0, 16.0));

    assert_eq!(Mat44::load_float4x4(&storage), mat);
}

// CPP: Mat44Tests::TestMat44LoadAligned
#[test]
fn test_mat44_load_aligned() {
    // Rust has one function for aligned and unaligned data
    let values = [
        Float4::new(1.0, 2.0, 3.0, 4.0),
        Float4::new(5.0, 6.0, 7.0, 8.0),
        Float4::new(9.0, 10.0, 11.0, 12.0),
        Float4::new(13.0, 14.0, 15.0, 16.0),
    ];
    let mat = Mat44::load_float4x4(&values);
    assert_eq!(
        mat,
        Mat44::new(
            Vec4::new(1.0, 2.0, 3.0, 4.0),
            Vec4::new(5.0, 6.0, 7.0, 8.0),
            Vec4::new(9.0, 10.0, 11.0, 12.0),
            Vec4::new(13.0, 14.0, 15.0, 16.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44MultiplyMat44
#[test]
fn test_mat44_multiply_mat44() {
    let mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    let mat2 = Mat44::new(
        Vec4::new(17.0, 18.0, 19.0, 20.0),
        Vec4::new(21.0, 22.0, 23.0, 24.0),
        Vec4::new(25.0, 26.0, 27.0, 28.0),
        Vec4::new(29.0, 30.0, 31.0, 32.0),
    );

    let result = mat * mat2;
    assert_eq!(
        result,
        Mat44::new(
            Vec4::new(538.0, 612.0, 686.0, 760.0),
            Vec4::new(650.0, 740.0, 830.0, 920.0),
            Vec4::new(762.0, 868.0, 974.0, 1080.0),
            Vec4::new(874.0, 996.0, 1118.0, 1240.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44Add
#[test]
fn test_mat44_add() {
    let mut mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    let mat2 = Mat44::new(
        Vec4::new(17.0, 18.0, 19.0, 20.0),
        Vec4::new(21.0, 22.0, 23.0, 24.0),
        Vec4::new(25.0, 26.0, 27.0, 28.0),
        Vec4::new(29.0, 30.0, 31.0, 32.0),
    );

    let result = mat + mat2;
    assert_eq!(
        result,
        Mat44::new(
            Vec4::new(18.0, 20.0, 22.0, 24.0),
            Vec4::new(26.0, 28.0, 30.0, 32.0),
            Vec4::new(34.0, 36.0, 38.0, 40.0),
            Vec4::new(42.0, 44.0, 46.0, 48.0)
        )
    );

    mat += mat2;
    assert_eq!(
        mat,
        Mat44::new(
            Vec4::new(18.0, 20.0, 22.0, 24.0),
            Vec4::new(26.0, 28.0, 30.0, 32.0),
            Vec4::new(34.0, 36.0, 38.0, 40.0),
            Vec4::new(42.0, 44.0, 46.0, 48.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44Sub
#[test]
fn test_mat44_sub() {
    let mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    let mat2 = Mat44::new(
        Vec4::new(32.0, 31.0, 30.0, 29.0),
        Vec4::new(28.0, 27.0, 26.0, 25.0),
        Vec4::new(24.0, 23.0, 22.0, 21.0),
        Vec4::new(20.0, 19.0, 18.0, 17.0),
    );

    let result = mat - mat2;
    assert_eq!(
        result,
        Mat44::new(
            Vec4::new(-31.0, -29.0, -27.0, -25.0),
            Vec4::new(-23.0, -21.0, -19.0, -17.0),
            Vec4::new(-15.0, -13.0, -11.0, -9.0),
            Vec4::new(-7.0, -5.0, -3.0, -1.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44Negate
#[test]
fn test_mat44_negate() {
    let mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );

    let result = -mat;
    assert_eq!(
        result,
        Mat44::new(
            Vec4::new(-1.0, -2.0, -3.0, -4.0),
            Vec4::new(-5.0, -6.0, -7.0, -8.0),
            Vec4::new(-9.0, -10.0, -11.0, -12.0),
            Vec4::new(-13.0, -14.0, -15.0, -16.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44MultiplyVec3
#[test]
fn test_mat44_multiply_vec3() {
    let mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    let vec = Vec3::new(17.0, 18.0, 19.0);

    let mut result = mat * vec;
    assert_eq!(result, Vec3::new(291.0, 346.0, 401.0));

    result = mat.multiply_3x3(vec);
    assert_eq!(result, Vec3::new(278.0, 332.0, 386.0));

    result = mat.multiply_3x3_transposed(vec);
    assert_eq!(result, Vec3::new(110.0, 326.0, 542.0));
}

// CPP: Mat44Tests::TestMat44MultiplyVec4
#[test]
fn test_mat44_multiply_vec4() {
    let mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    let vec = Vec4::new(17.0, 18.0, 19.0, 20.0);

    let result = mat * vec;
    assert_eq!(result, Vec4::new(538.0, 612.0, 686.0, 760.0));
}

// CPP: Mat44Tests::TestMat44Scale#2
#[test]
fn test_mat44_scale_2() {
    let mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    let mut result = mat * 2.0;
    assert_eq!(
        result,
        Mat44::new(
            Vec4::new(2.0, 4.0, 6.0, 8.0),
            Vec4::new(10.0, 12.0, 14.0, 16.0),
            Vec4::new(18.0, 20.0, 22.0, 24.0),
            Vec4::new(26.0, 28.0, 30.0, 32.0)
        )
    );
    assert_ne!(result, mat);
    result *= 0.5;
    assert_eq!(result, mat);
}

// CPP: Mat44Tests::TestMat44Transposed
#[test]
fn test_mat44_transposed() {
    let mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    let result = mat.transposed();
    assert_eq!(
        result,
        Mat44::new(
            Vec4::new(1.0, 5.0, 9.0, 13.0),
            Vec4::new(2.0, 6.0, 10.0, 14.0),
            Vec4::new(3.0, 7.0, 11.0, 15.0),
            Vec4::new(4.0, 8.0, 12.0, 16.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44Transposed3x3
#[test]
fn test_mat44_transposed_3x3() {
    let mat = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    let result = mat.transposed_3x3();
    assert_eq!(
        result,
        Mat44::new(
            Vec4::new(1.0, 5.0, 9.0, 0.0),
            Vec4::new(2.0, 6.0, 10.0, 0.0),
            Vec4::new(3.0, 7.0, 11.0, 0.0),
            Vec4::new(0.0, 0.0, 0.0, 1.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44Multiply3x3
#[test]
fn test_mat44_multiply_3x3() {
    let mat1 = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 0.0),
        Vec4::new(4.0, 5.0, 6.0, 0.0),
        Vec4::new(7.0, 8.0, 9.0, 0.0),
        Vec4::new(10.0, 11.0, 12.0, 1.0),
    );
    let mat2 = Mat44::new(
        Vec4::new(13.0, 14.0, 15.0, 0.0),
        Vec4::new(16.0, 17.0, 18.0, 0.0),
        Vec4::new(19.0, 20.0, 21.0, 0.0),
        Vec4::new(22.0, 23.0, 24.0, 1.0),
    );
    let result = mat1.multiply_3x3_mat(mat2);
    assert_eq!(result.get_column4(3), Vec4::new(0.0, 0.0, 0.0, 1.0));
    let result2 = mat1.get_rotation_safe() * mat2.get_rotation_safe();
    assert_eq!(result, result2);
}

// CPP: Mat44Tests::TestMat44Multiply3x3LeftTransposed
#[test]
fn test_mat44_multiply_3x3_left_transposed() {
    let mat1 = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    let mat2 = Mat44::new(
        Vec4::new(17.0, 18.0, 19.0, 20.0),
        Vec4::new(21.0, 22.0, 23.0, 24.0),
        Vec4::new(25.0, 26.0, 27.0, 28.0),
        Vec4::new(29.0, 30.0, 31.0, 32.0),
    );
    let result = mat1.multiply_3x3_left_transposed(mat2);
    assert_eq!(result.get_column4(3), Vec4::new(0.0, 0.0, 0.0, 1.0));
    let result2 = mat1.get_rotation_safe().transposed() * mat2.get_rotation_safe();
    assert_eq!(result, result2);
}

// CPP: Mat44Tests::TestMat44Multiply3x3RightTransposed
#[test]
fn test_mat44_multiply_3x3_right_transposed() {
    let mat1 = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 0.0),
        Vec4::new(4.0, 5.0, 6.0, 0.0),
        Vec4::new(7.0, 8.0, 9.0, 0.0),
        Vec4::new(10.0, 11.0, 12.0, 1.0),
    );
    let mat2 = Mat44::new(
        Vec4::new(13.0, 14.0, 15.0, 0.0),
        Vec4::new(16.0, 17.0, 18.0, 0.0),
        Vec4::new(19.0, 20.0, 21.0, 0.0),
        Vec4::new(22.0, 23.0, 24.0, 1.0),
    );
    let result = mat1.multiply_3x3_right_transposed(mat2);
    assert_eq!(result.get_column4(3), Vec4::new(0.0, 0.0, 0.0, 1.0));
    let result2 = mat1.get_rotation_safe() * mat2.get_rotation_safe().transposed();
    assert_eq!(result, result2);
}

// CPP: Mat44Tests::TestMat44Inversed
#[test]
fn test_mat44_inversed() {
    let mat = Mat44::new(
        Vec4::new(2.0, 3.0, 5.0, 7.0),
        Vec4::new(11.0, 13.0, 17.0, 19.0),
        Vec4::new(23.0, 29.0, 31.0, 37.0),
        Vec4::new(41.0, 43.0, 47.0, 53.0),
    );
    let inverse = mat.inversed();
    let identity = mat * inverse;
    assert!(identity.is_close(Mat44::identity(), 2.0e-12));
}

// CPP: Mat44Tests::TestMat44Inversed3x3
#[test]
fn test_mat44_inversed_3x3() {
    let mat = Mat44::new(
        Vec4::new(2.0, 3.0, 5.0, 0.0),
        Vec4::new(11.0, 13.0, 17.0, 0.0),
        Vec4::new(23.0, 29.0, 31.0, 0.0),
        Vec4::new(41.0, 43.0, 47.0, 53.0),
    );
    let inverse = mat.inversed_3x3();
    assert_eq!(inverse.get_column4(3), Vec4::new(0.0, 0.0, 0.0, 1.0));
    let identity = mat.multiply_3x3_mat(inverse);
    assert!(identity.is_close(Mat44::identity(), 4.0e-12));
}

// CPP: Mat44Tests::TestMat44SetInversed3x3
#[test]
fn test_mat44_set_inversed_3x3() {
    let mut mat = Mat44::new(
        Vec4::new(2.0, 3.0, 5.0, 0.0),
        Vec4::new(11.0, 13.0, 17.0, 0.0),
        Vec4::new(23.0, 29.0, 31.0, 0.0),
        Vec4::new(41.0, 43.0, 47.0, 53.0),
    );

    // First test succeeding inverse
    let inverse = mat.try_inversed_3x3().expect("the matrix is not singular");
    assert_eq!(inverse.get_column4(3), Vec4::new(0.0, 0.0, 0.0, 1.0));
    let identity = mat.multiply_3x3_mat(inverse);
    assert!(identity.is_close(Mat44::identity(), 4.0e-12));

    // Now make singular
    mat.set_column4(0, Vec4::zero());
    assert_eq!(mat.try_inversed_3x3(), None);
}

// CPP: Mat44Tests::TestMat44GetDeterminant3x3
#[test]
fn test_mat44_get_determinant_3x3() {
    let mat = Mat44::new(
        Vec4::new(2.0, 3.0, 5.0, 7.0),
        Vec4::new(11.0, 13.0, 17.0, 19.0),
        Vec4::new(23.0, 29.0, 31.0, 37.0),
        Vec4::new(41.0, 43.0, 47.0, 53.0),
    );
    assert_eq!(mat.get_determinant_3x3(), 70.0);
}

// CPP: Mat44Tests::TestMat44Adjointed3x3
#[test]
fn test_mat44_adjointed_3x3() {
    let mat = Mat44::new(
        Vec4::new(2.0, 3.0, 5.0, 7.0),
        Vec4::new(11.0, 13.0, 17.0, 19.0),
        Vec4::new(23.0, 29.0, 31.0, 37.0),
        Vec4::new(41.0, 43.0, 47.0, 53.0),
    );
    let result = mat.adjointed_3x3();
    assert_eq!(
        result,
        Mat44::new(
            Vec4::new(-90.0, 52.0, -14.0, 0.0),
            Vec4::new(50.0, -53.0, 21.0, 0.0),
            Vec4::new(20.0, 11.0, -7.0, 0.0),
            Vec4::new(0.0, 0.0, 0.0, 1.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44RotationXYZ
#[test]
fn test_mat44_rotation_xyz() {
    let mut rot = Mat44::rotation_x(0.5 * JPH_PI);
    let mut v = rot * Vec3::new(1.0, 0.0, 0.0);
    assert_eq!(v, Vec3::new(1.0, 0.0, 0.0));
    v = rot * Vec3::new(0.0, 1.0, 0.0);
    assert_approx!(v, Vec3::new(0.0, 0.0, 1.0));
    v = rot * Vec3::new(0.0, 0.0, 1.0);
    assert_approx!(v, Vec3::new(0.0, -1.0, 0.0));

    rot = Mat44::rotation_y(0.5 * JPH_PI);
    v = rot * Vec3::new(1.0, 0.0, 0.0);
    assert_approx!(v, Vec3::new(0.0, 0.0, -1.0));
    v = rot * Vec3::new(0.0, 1.0, 0.0);
    assert_eq!(v, Vec3::new(0.0, 1.0, 0.0));
    v = rot * Vec3::new(0.0, 0.0, 1.0);
    assert_approx!(v, Vec3::new(1.0, 0.0, 0.0));

    rot = Mat44::rotation_z(0.5 * JPH_PI);
    v = rot * Vec3::new(1.0, 0.0, 0.0);
    assert_approx!(v, Vec3::new(0.0, 1.0, 0.0));
    v = rot * Vec3::new(0.0, 1.0, 0.0);
    assert_approx!(v, Vec3::new(-1.0, 0.0, 0.0));
    v = rot * Vec3::new(0.0, 0.0, 1.0);
    assert_eq!(v, Vec3::new(0.0, 0.0, 1.0));
}

// CPP: Mat44Tests::TestMat44RotationAxisAngle
#[test]
fn test_mat44_rotation_axis_angle() {
    let mut r1 = Mat44::rotation_x(0.1 * JPH_PI);
    let mut r2 = Mat44::rotation_axis_angle(Vec3::new(1.0, 0.0, 0.0), 0.1 * JPH_PI);
    assert_approx!(r1, r2);

    r1 = Mat44::rotation_y(0.2 * JPH_PI);
    r2 = Mat44::rotation_axis_angle(Vec3::new(0.0, 1.0, 0.0), 0.2 * JPH_PI);
    assert_approx!(r1, r2);

    r1 = Mat44::rotation_z(0.3 * JPH_PI);
    r2 = Mat44::rotation_axis_angle(Vec3::new(0.0, 0.0, 1.0), 0.3 * JPH_PI);
    assert_approx!(r1, r2);
}

// CPP: Mat44Tests::TestMat44CrossProduct
#[test]
fn test_mat44_cross_product() {
    let v1 = Vec3::new(1.0, 2.0, 3.0);
    let v2 = Vec3::new(4.0, 5.0, 6.0);
    let v3 = v1.cross(v2);
    let v4 = Mat44::cross_product(v1) * v2;
    assert_eq!(v3, v4);
}

// CPP: Mat44Tests::TestMat44OuterProduct
#[test]
fn test_mat44_outer_product() {
    let v1 = Vec3::new(1.0, 2.0, 3.0);
    let v2 = Vec3::new(4.0, 5.0, 6.0);
    assert_eq!(
        Mat44::outer_product(v1, v2),
        Mat44::new(
            Vec4::new(1.0 * 4.0, 2.0 * 4.0, 3.0 * 4.0, 0.0),
            Vec4::new(1.0 * 5.0, 2.0 * 5.0, 3.0 * 5.0, 0.0),
            Vec4::new(1.0 * 6.0, 2.0 * 6.0, 3.0 * 6.0, 0.0),
            Vec4::new(0.0, 0.0, 0.0, 1.0)
        )
    );
}

// CPP: Mat44Tests::TestMat44QuatLeftMultiply
#[test]
fn test_mat44_quat_left_multiply() {
    let p = Quat::new(2.0, 3.0, 4.0, 1.0);
    let q = Quat::new(6.0, 7.0, 8.0, 5.0);

    let r1 = p * q;
    let r2 = Quat::from(Mat44::quat_left_multiply(p) * q.get_xyzw());
    assert_eq!(r1, r2);
}

// CPP: Mat44Tests::TestMat44QuatRightMultiply
#[test]
fn test_mat44_quat_right_multiply() {
    let p = Quat::new(2.0, 3.0, 4.0, 1.0);
    let q = Quat::new(6.0, 7.0, 8.0, 5.0);

    let r1 = q * p;
    let r2 = Quat::from(Mat44::quat_right_multiply(p) * q.get_xyzw());
    assert_eq!(r1, r2);
}

// CPP: Mat44Tests::TestMat44InverseRotateTranslate
#[test]
fn test_mat44_inverse_rotate_translate() {
    let rot = Quat::rotation(Vec3::new(0.0, 1.0, 0.0), 0.2 * JPH_PI);
    let pos = Vec3::new(2.0, 3.0, 4.0);

    let m1 = Mat44::rotation_translation(rot, pos).inversed();
    let m2 = Mat44::inverse_rotation_translation(rot, pos);

    assert_approx!(m1, m2);
}

// CPP: Mat44Tests::TestMat44InversedRotationTranslation
#[test]
fn test_mat44_inversed_rotation_translation() {
    let rot = Quat::rotation(Vec3::new(0.0, 1.0, 0.0), 0.2 * JPH_PI);
    let pos = Vec3::new(2.0, 3.0, 4.0);

    let m1 = Mat44::rotation_translation(rot, pos).inversed_rotation_translation();
    let m2 = Mat44::inverse_rotation_translation(rot, pos);

    assert_approx!(m1, m2);
}

// CPP: Mat44Tests::TestMat44Decompose
#[test]
fn test_mat44_decompose() {
    let rotation = Mat44::rotation_x(0.1 * JPH_PI) * Mat44::rotation_z(0.2 * JPH_PI);
    let scale = Vec3::new(-1.0, 2.0, 3.0);
    let mat = rotation * Mat44::scale(scale);
    // Left handed
    assert!(mat.get_determinant_3x3() < 0.0);

    let (new_rotation, new_scale) = mat.decompose();
    // Right handed
    assert!(new_rotation.get_determinant_3x3() > 0.0);

    let mat2 = new_rotation * Mat44::scale(new_scale);
    assert!(mat.is_close(mat2, 1.0e-12));
}

// CPP: Mat44Tests::TestMat44PrePostScaled
#[test]
fn test_mat44_pre_post_scaled() {
    let m = Mat44::new(
        Vec4::new(2.0, 3.0, 4.0, 0.0),
        Vec4::new(5.0, 6.0, 7.0, 0.0),
        Vec4::new(8.0, 9.0, 10.0, 0.0),
        Vec4::new(11.0, 12.0, 13.0, 1.0),
    );
    let v = Vec3::new(14.0, 15.0, 16.0);

    assert_eq!(m.pre_scaled(v), m * Mat44::scale(v));
    assert_eq!(m.post_scaled(v), Mat44::scale(v) * m);
}

// CPP: Mat44Tests::TestMat44PrePostTranslated
#[test]
fn test_mat44_pre_post_translated() {
    let m = Mat44::new(
        Vec4::new(2.0, 3.0, 4.0, 0.0),
        Vec4::new(5.0, 6.0, 7.0, 0.0),
        Vec4::new(8.0, 9.0, 10.0, 0.0),
        Vec4::new(11.0, 12.0, 13.0, 1.0),
    );
    let v = Vec3::new(14.0, 15.0, 16.0);

    assert_eq!(m.pre_translated(v), m * Mat44::translation(v));
    assert_eq!(m.post_translated(v), Mat44::translation(v) * m);
}

// CPP: Mat44Tests::TestMat44Decompose#2
#[test]
fn test_mat44_decompose_2() {
    // Create a rotation/translation matrix
    let rot = Quat::rotation(Vec3::new(1.0, 1.0, 1.0).normalized(), 0.2 * JPH_PI);
    let pos = Vec3::new(2.0, 3.0, 4.0);
    let rotation_translation = Mat44::rotation_translation(rot, pos);

    // Scale the matrix
    let scale = Vec3::new(2.0, 1.0, 3.0);
    let m1 = rotation_translation * Mat44::scale(scale);

    // Decompose scale
    let (m2, scale_out) = m1.decompose();

    // Check individual components
    assert_approx!(rotation_translation, m2);
    assert_approx!(scale, scale_out);
}

// CPP: Mat44Tests::TestMat44DecomposeSkewed
#[test]
fn test_mat44_decompose_skewed() {
    // Create a rotation/translation matrix
    let rot = Quat::rotation(Vec3::new(1.0, 1.0, 1.0).normalized(), 0.2 * JPH_PI);
    let pos = Vec3::new(2.0, 3.0, 4.0);
    let rotation_translation = Mat44::rotation_translation(rot, pos);

    // Skew the matrix by applying a non-uniform scale
    let skewed_rotation_translation = Mat44::scale(Vec3::new(1.0, 0.99, 0.98)) * rotation_translation;
    let val: f32 = skewed_rotation_translation
        .get_axis_x()
        .cross(skewed_rotation_translation.get_axis_y())
        .dot(skewed_rotation_translation.get_axis_z());
    // Check not matrix is no longer perpendicular
    assert!((val - 1.0).abs() > 0.01);

    // Scale the matrix
    let scale = Vec3::new(2.0, 1.0, 3.0);
    let m1 = skewed_rotation_translation * Mat44::scale(scale);

    // Decompose scale
    let (m2, scale_out) = m1.decompose();

    // Check individual components
    // Check X axis didn't change
    assert_approx!(m2.get_axis_x(), skewed_rotation_translation.get_axis_x().normalized());
    // Y axis may move a bit
    assert_approx!(m2.get_axis_y(), skewed_rotation_translation.get_axis_y().normalized(), 0.003);
    // Z axis may move a bit
    assert_approx!(m2.get_axis_z(), skewed_rotation_translation.get_axis_z().normalized(), 0.02);
    // Check perpendicular
    assert_approx!(m2.get_axis_x().cross(m2.get_axis_y()).dot(m2.get_axis_z()), 1.0);
    // Scale may change a bit
    assert_approx!(scale, scale_out, 0.05);
}

// CPP: Mat44Tests::TestDMat44GetQuaternion
#[test]
fn test_dmat44_get_quaternion() {
    let rot = Quat::rotation(Vec3::new(1.0, 1.0, 1.0).normalized(), 0.2 * JPH_PI);
    let mat = Mat44::rotation(rot);
    assert_approx!(mat.get_quaternion(), rot);
}

// CPP: Mat44Tests::TestDMat44ConvertToString
#[test]
fn test_dmat44_convert_to_string() {
    let v = Mat44::new(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        Vec4::new(13.0, 14.0, 15.0, 16.0),
    );
    assert_eq!(v.to_string(), "1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16");
}
