// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::*;
use rustyjolt_math::*;

// CPP: DMat44Tests::TestDMat44Zero
#[test]
fn test_dmat44_zero() {
    let zero = DMat44::zero();

    assert_eq!(
        zero,
        DMat44::with_translation(
            Vec4::new(0.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 0.0, 0.0),
            DVec3::new(0.0, 0.0, 0.0)
        )
    );
    assert_eq!(zero.get_axis_x(), Vec3::zero());
    assert_eq!(zero.get_axis_y(), Vec3::zero());
    assert_eq!(zero.get_axis_z(), Vec3::zero());
    assert_eq!(zero.get_translation(), DVec3::zero());
}

// CPP: DMat44Tests::TestDMat44Identity
#[test]
fn test_dmat44_identity() {
    let identity = DMat44::identity();

    assert_eq!(
        identity,
        DMat44::with_translation(
            Vec4::new(1.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 1.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 1.0, 0.0),
            DVec3::new(0.0, 0.0, 0.0)
        )
    );

    // Check non-equality
    assert_ne!(
        identity,
        DMat44::with_translation(
            Vec4::new(0.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 1.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 1.0, 0.0),
            DVec3::new(0.0, 0.0, 0.0)
        )
    );
    assert_ne!(
        identity,
        DMat44::with_translation(
            Vec4::new(1.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 1.0, 0.0),
            DVec3::new(0.0, 0.0, 0.0)
        )
    );
    assert_ne!(
        identity,
        DMat44::with_translation(
            Vec4::new(1.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 1.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 0.0, 0.0),
            DVec3::new(0.0, 0.0, 0.0)
        )
    );
    assert_ne!(
        identity,
        DMat44::with_translation(
            Vec4::new(1.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 1.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 1.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0)
        )
    );
}

// CPP: DMat44Tests::TestDMat44Construct
#[test]
fn test_dmat44_construct() {
    let mat = DMat44::with_translation(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        DVec3::new(13.0, 14.0, 15.0),
    );

    assert_eq!(mat.get_column4(0), Vec4::new(1.0, 2.0, 3.0, 4.0));
    assert_eq!(mat.get_column4(1), Vec4::new(5.0, 6.0, 7.0, 8.0));
    assert_eq!(mat.get_column4(2), Vec4::new(9.0, 10.0, 11.0, 12.0));
    assert_eq!(mat.get_translation(), DVec3::new(13.0, 14.0, 15.0));

    let mat2 = mat;

    assert_eq!(mat2.get_column4(0), Vec4::new(1.0, 2.0, 3.0, 4.0));
    assert_eq!(mat2.get_column4(1), Vec4::new(5.0, 6.0, 7.0, 8.0));
    assert_eq!(mat2.get_column4(2), Vec4::new(9.0, 10.0, 11.0, 12.0));
    assert_eq!(mat2.get_translation(), DVec3::new(13.0, 14.0, 15.0));
}

// CPP: DMat44Tests::TestDMat44Scale
#[test]
fn test_dmat44_scale() {
    assert_eq!(
        DMat44::scale(Vec3::new(2.0, 3.0, 4.0)),
        DMat44::with_translation(
            Vec4::new(2.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 3.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 4.0, 0.0),
            DVec3::new(0.0, 0.0, 0.0)
        )
    );
}

// CPP: DMat44Tests::TestDMat44Rotation
#[test]
fn test_dmat44_rotation() {
    let mat = DMat44::with_translation(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        DVec3::new(13.0, 14.0, 15.0),
    );
    assert_eq!(
        mat.get_rotation(),
        Mat44::new(
            Vec4::new(1.0, 2.0, 3.0, 4.0),
            Vec4::new(5.0, 6.0, 7.0, 8.0),
            Vec4::new(9.0, 10.0, 11.0, 12.0),
            Vec4::new(0.0, 0.0, 0.0, 1.0)
        )
    );
}

// CPP: DMat44Tests::TestMat44SetRotation
#[test]
fn test_mat44_set_rotation() {
    let mut mat = DMat44::with_translation(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        DVec3::new(13.0, 14.0, 15.0),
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
        DMat44::with_translation(
            Vec4::new(17.0, 18.0, 19.0, 20.0),
            Vec4::new(21.0, 22.0, 23.0, 24.0),
            Vec4::new(25.0, 26.0, 27.0, 28.0),
            DVec3::new(13.0, 14.0, 15.0)
        )
    );
}

// CPP: DMat44Tests::TestDMat44Rotation#2
#[test]
fn test_dmat44_rotation_2() {
    let q = Quat::rotation(Vec3::new(1.0, 1.0, 1.0).normalized(), 0.2 * JPH_PI);
    assert_eq!(DMat44::rotation(q).to_mat44(), Mat44::rotation(q));
}

// CPP: DMat44Tests::TestDMat44Translation
#[test]
fn test_dmat44_translation() {
    assert_eq!(
        DMat44::translation(DVec3::new(1.0, 2.0, 3.0)),
        DMat44::with_translation(
            Vec4::new(1.0, 0.0, 0.0, 0.0),
            Vec4::new(0.0, 1.0, 0.0, 0.0),
            Vec4::new(0.0, 0.0, 1.0, 0.0),
            DVec3::new(1.0, 2.0, 3.0)
        )
    );
}

// CPP: DMat44Tests::TestDMat44RotationTranslation
#[test]
fn test_dmat44_rotation_translation() {
    let q = Quat::rotation(Vec3::new(1.0, 1.0, 1.0).normalized(), 0.2 * JPH_PI);
    assert_eq!(
        DMat44::rotation_translation(q, DVec3::new(1.0, 2.0, 3.0)).to_mat44(),
        Mat44::rotation_translation(q, Vec3::new(1.0, 2.0, 3.0))
    );
}

// CPP: DMat44Tests::TestDMat44MultiplyMat44
#[test]
fn test_dmat44_multiply_mat44() {
    let mat = DMat44::with_translation(
        Vec4::new(1.0, 2.0, 3.0, 0.0),
        Vec4::new(5.0, 6.0, 7.0, 0.0),
        Vec4::new(9.0, 10.0, 11.0, 0.0),
        DVec3::new(13.0, 14.0, 15.0),
    );
    let mat2 = Mat44::new(
        Vec4::new(17.0, 18.0, 19.0, 0.0),
        Vec4::new(21.0, 22.0, 23.0, 0.0),
        Vec4::new(25.0, 26.0, 27.0, 0.0),
        Vec4::new(29.0, 30.0, 31.0, 1.0),
    );

    let result = mat * mat2;
    assert_eq!(
        result,
        DMat44::with_translation(
            Vec4::new(278.0, 332.0, 386.0, 0.0),
            Vec4::new(338.0, 404.0, 470.0, 0.0),
            Vec4::new(398.0, 476.0, 554.0, 0.0),
            DVec3::new(471.0, 562.0, 653.0)
        )
    );
}

// CPP: DMat44Tests::TestDMat44MultiplyDMat44
#[test]
fn test_dmat44_multiply_dmat44() {
    let mat = DMat44::with_translation(
        Vec4::new(1.0, 2.0, 3.0, 0.0),
        Vec4::new(5.0, 6.0, 7.0, 0.0),
        Vec4::new(9.0, 10.0, 11.0, 0.0),
        DVec3::new(13.0, 14.0, 15.0),
    );
    let mat2 = DMat44::with_translation(
        Vec4::new(17.0, 18.0, 19.0, 0.0),
        Vec4::new(21.0, 22.0, 23.0, 0.0),
        Vec4::new(25.0, 26.0, 27.0, 0.0),
        DVec3::new(29.0, 30.0, 31.0),
    );

    let result = mat * mat2;
    assert_eq!(
        result,
        DMat44::with_translation(
            Vec4::new(278.0, 332.0, 386.0, 0.0),
            Vec4::new(338.0, 404.0, 470.0, 0.0),
            Vec4::new(398.0, 476.0, 554.0, 0.0),
            DVec3::new(471.0, 562.0, 653.0)
        )
    );
}

// CPP: DMat44Tests::TestDMat44MultiplyVec3
#[test]
fn test_dmat44_multiply_vec3() {
    let mat = DMat44::with_translation(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        DVec3::new(13.0, 14.0, 15.0),
    );
    let vec = Vec3::new(17.0, 18.0, 19.0);

    let result = mat * DVec3::from(vec);
    assert_eq!(result, DVec3::new(291.0, 346.0, 401.0));

    let result2 = mat * vec;
    assert_eq!(result2, DVec3::new(291.0, 346.0, 401.0));

    let result3 = mat.multiply_3x3(vec);
    assert_eq!(result3, Vec3::new(278.0, 332.0, 386.0));

    let result4 = mat.multiply_3x3_transposed(vec);
    assert_eq!(result4, Vec3::new(110.0, 326.0, 542.0));
}

// CPP: DMat44Tests::TestDMat44Inversed
#[test]
fn test_dmat44_inversed() {
    let mat = DMat44::with_translation(
        Vec4::new(1.0, 16.0, 2.0, 0.0),
        Vec4::new(2.0, 8.0, 4.0, 0.0),
        Vec4::new(8.0, 4.0, 1.0, 0.0),
        DVec3::new(4.0, 2.0, 8.0),
    );
    let inverse = mat.inversed();
    let identity = mat * inverse;
    assert_approx!(identity, DMat44::identity());
}

// CPP: DMat44Tests::TestDMat44InverseRotateTranslate
#[test]
fn test_dmat44_inverse_rotate_translate() {
    let rot = Quat::rotation(Vec3::new(0.0, 1.0, 0.0), 0.2 * JPH_PI);
    let pos = DVec3::new(2.0, 3.0, 4.0);

    let m1 = DMat44::rotation_translation(rot, pos).inversed();
    let m2 = DMat44::inverse_rotation_translation(rot, pos);

    assert_approx!(m1, m2);
}

// CPP: DMat44Tests::TestDMat44InversedRotationTranslation
#[test]
fn test_dmat44_inversed_rotation_translation() {
    let rot = Quat::rotation(Vec3::new(0.0, 1.0, 0.0), 0.2 * JPH_PI);
    let pos = DVec3::new(2.0, 3.0, 4.0);

    let m1 = DMat44::rotation_translation(rot, pos).inversed_rotation_translation();
    let m2 = DMat44::inverse_rotation_translation(rot, pos);

    assert_approx!(m1, m2);
}

// CPP: DMat44Tests::TestDMat44PrePostScaled
#[test]
fn test_dmat44_pre_post_scaled() {
    let m = DMat44::with_translation(
        Vec4::new(2.0, 3.0, 4.0, 0.0),
        Vec4::new(5.0, 6.0, 7.0, 0.0),
        Vec4::new(8.0, 9.0, 10.0, 0.0),
        DVec3::new(11.0, 12.0, 13.0),
    );
    let v = Vec3::new(14.0, 15.0, 16.0);

    assert_eq!(m.pre_scaled(v), m * DMat44::scale(v));
    assert_eq!(m.post_scaled(v), DMat44::scale(v) * m);
}

// CPP: DMat44Tests::TestDMat44PrePostTranslated
#[test]
fn test_dmat44_pre_post_translated() {
    let m = DMat44::with_translation(
        Vec4::new(2.0, 3.0, 4.0, 0.0),
        Vec4::new(5.0, 6.0, 7.0, 0.0),
        Vec4::new(8.0, 9.0, 10.0, 0.0),
        DVec3::new(11.0, 12.0, 13.0),
    );
    let v = Vec3::new(14.0, 15.0, 16.0);

    assert_approx!(m.pre_translated(v), m * DMat44::translation(DVec3::from(v)));
    assert_approx!(m.post_translated(v), DMat44::translation(DVec3::from(v)) * m);
}

// CPP: DMat44Tests::TestDMat44Decompose
#[test]
fn test_dmat44_decompose() {
    // Create a rotation/translation matrix
    let rot = Quat::rotation(Vec3::new(1.0, 1.0, 1.0).normalized(), 0.2 * JPH_PI);
    let pos = DVec3::new(2.0, 3.0, 4.0);
    let rotation_translation = DMat44::rotation_translation(rot, pos);

    // Scale the matrix
    let scale = Vec3::new(2.0, 1.0, 3.0);
    let m1 = rotation_translation * DMat44::scale(scale);

    // Decompose scale
    let (m2, scale_out) = m1.decompose();

    // Check individual components
    assert_approx!(rotation_translation, m2);
    assert_approx!(scale, scale_out);
}

// CPP: DMat44Tests::TestDMat44ToMat44
#[test]
fn test_dmat44_to_mat44() {
    let mat = DMat44::with_translation(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        DVec3::new(13.0, 14.0, 15.0),
    );
    assert_eq!(
        mat.to_mat44(),
        Mat44::new(
            Vec4::new(1.0, 2.0, 3.0, 4.0),
            Vec4::new(5.0, 6.0, 7.0, 8.0),
            Vec4::new(9.0, 10.0, 11.0, 12.0),
            Vec4::new(13.0, 14.0, 15.0, 1.0)
        )
    );
}

// CPP: DMat44Tests::TestDMat44Column
#[test]
fn test_dmat44_column() {
    let mut mat = DMat44::zero();
    mat.set_column4(0, Vec4::new(1.0, 2.0, 3.0, 4.0));
    assert_eq!(mat.get_column4(0), Vec4::new(1.0, 2.0, 3.0, 4.0));
    mat.set_column3(0, Vec3::new(5.0, 6.0, 7.0));
    assert_eq!(mat.get_column3(0), Vec3::new(5.0, 6.0, 7.0));
    assert_eq!(mat.get_column4(0), Vec4::new(5.0, 6.0, 7.0, 0.0));

    mat.set_axis_x(Vec3::new(8.0, 9.0, 10.0));
    mat.set_axis_y(Vec3::new(11.0, 12.0, 13.0));
    mat.set_axis_z(Vec3::new(14.0, 15.0, 16.0));
    mat.set_translation(DVec3::new(17.0, 18.0, 19.0));
    assert_eq!(mat.get_axis_x(), Vec3::new(8.0, 9.0, 10.0));
    assert_eq!(mat.get_axis_y(), Vec3::new(11.0, 12.0, 13.0));
    assert_eq!(mat.get_axis_z(), Vec3::new(14.0, 15.0, 16.0));
    assert_eq!(mat.get_translation(), DVec3::new(17.0, 18.0, 19.0));
}

// CPP: DMat44Tests::TestDMat44Transposed
#[test]
fn test_dmat44_transposed() {
    let mat = DMat44::with_translation(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        DVec3::new(13.0, 14.0, 15.0),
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

// CPP: DMat44Tests::TestDMat44GetQuaternion
#[test]
fn test_dmat44_get_quaternion() {
    let rot = Quat::rotation(Vec3::new(1.0, 1.0, 1.0).normalized(), 0.2 * JPH_PI);
    let mat = DMat44::rotation(rot);
    assert_approx!(mat.get_quaternion(), rot);
}

// CPP: DMat44Tests::TestDMat44PrePostTranslated#2
#[test]
fn test_dmat44_pre_post_translated_2() {
    let m = DMat44::with_translation(
        Vec4::new(2.0, 3.0, 4.0, 0.0),
        Vec4::new(5.0, 6.0, 7.0, 0.0),
        Vec4::new(8.0, 9.0, 10.0, 0.0),
        DVec3::new(11.0, 12.0, 13.0),
    );
    let v = DVec3::new(14.0, 15.0, 16.0);

    assert_eq!(m.pre_translated_d(v), m * DMat44::translation(v));
    assert_eq!(m.post_translated(v), DMat44::translation(v) * m);
}

// CPP: DMat44Tests::TestDMat44ConvertToString
#[test]
fn test_dmat44_convert_to_string() {
    let v = DMat44::with_translation(
        Vec4::new(1.0, 2.0, 3.0, 4.0),
        Vec4::new(5.0, 6.0, 7.0, 8.0),
        Vec4::new(9.0, 10.0, 11.0, 12.0),
        DVec3::new(13.0, 14.0, 15.0),
    );
    assert_eq!(v.to_string(), "1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15");
}
