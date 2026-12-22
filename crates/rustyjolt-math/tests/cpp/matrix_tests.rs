// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::*;

// CPP: MatrixTests::TestMatrixEquals
#[test]
fn test_matrix_equals() {
    let m1 = Matrix::<3, 5>::zero();
    let m2 = Matrix::<3, 5>::zero();
    let m3 = Matrix::<3, 5>::identity();

    assert!(m1 == m2);
    assert!(!(m1 != m2));
    assert!(m1 != m3);
    assert!(!(m1 == m3));
}

// CPP: MatrixTests::TestMatrixStream
#[test]
fn test_matrix_stream() {
    let m1 = Matrix::<3, 5>::identity();

    assert_eq!(m1.to_string(), "[1, 0, 0], [0, 1, 0], [0, 0, 1], [0, 0, 0], [0, 0, 0]");
}

// CPP: MatrixTests::TestMatrixZero
#[test]
fn test_matrix_zero() {
    let m = Matrix::<3, 5>::zero();

    for r in 0..3 {
        for c in 0..5 {
            assert_eq!(m[(r, c)], 0.0);
        }
    }
}

// CPP: MatrixTests::TestMatrixIdentity
#[test]
fn test_matrix_identity() {
    let m = Matrix::<3, 5>::identity();

    for r in 0..3 {
        for c in 0..5 {
            assert_eq!(m[(r, c)], if r == c { 1.0 } else { 0.0 });
        }
    }
}

// CPP: MatrixTests::TestMatrixMultiply
#[test]
fn test_matrix_multiply() {
    let mut m1 = Matrix::<3, 5>::zero();
    let mut m2 = Matrix::<5, 4>::zero();

    for r in 0..3 {
        for c in 0..5 {
            m1[(r, c)] = (r * 5 + c + 1) as f32;
        }
    }

    for r in 0..5 {
        for c in 0..4 {
            m2[(r, c)] = (r * 4 + c + 1) as f32;
        }
    }

    let m3: Matrix<3, 4> = m1 * m2;

    assert_eq!(m3[(0, 0)], 175.0);
    assert_eq!(m3[(1, 0)], 400.0);
    assert_eq!(m3[(2, 0)], 625.0);
    assert_eq!(m3[(0, 1)], 190.0);
    assert_eq!(m3[(1, 1)], 440.0);
    assert_eq!(m3[(2, 1)], 690.0);
    assert_eq!(m3[(0, 2)], 205.0);
    assert_eq!(m3[(1, 2)], 480.0);
    assert_eq!(m3[(2, 2)], 755.0);
    assert_eq!(m3[(0, 3)], 220.0);
    assert_eq!(m3[(1, 3)], 520.0);
    assert_eq!(m3[(2, 3)], 820.0);
}

// CPP: MatrixTests::TestMatrixInversed
#[test]
fn test_matrix_inversed() {
    let mut mat = Matrix::<4, 4>::zero();
    mat[(1, 0)] = 4.0;
    mat[(3, 0)] = 8.0;
    mat[(0, 1)] = 2.0;
    mat[(2, 1)] = 16.0;
    mat[(1, 2)] = 16.0;
    mat[(3, 2)] = 4.0;
    mat[(0, 3)] = 8.0;
    mat[(2, 3)] = 2.0;
    let mut inverse = Matrix::<4, 4>::zero();
    assert!(inverse.set_inversed(&mat));
    let identity = mat * inverse;
    assert_eq!(identity, Matrix::<4, 4>::identity());

    // Make non-invertible
    mat[(1, 0)] = 0.0;
    mat[(3, 0)] = 0.0;
    assert!(!inverse.set_inversed(&mat));
}

// CPP: MatrixTests::TestMatrix22Inversed
#[test]
fn test_matrix22_inversed() {
    // set_inversed is specialized for 2x2 matrices
    let mut mat = Matrix::<2, 2>::zero();
    mat[(0, 0)] = 1.0;
    mat[(0, 1)] = 2.0;
    mat[(1, 0)] = 3.0;
    mat[(1, 1)] = 4.0;
    let mut inverse = Matrix::<2, 2>::zero();
    assert!(inverse.set_inversed(&mat));
    let identity = mat * inverse;
    assert_eq!(identity, Matrix::<2, 2>::identity());

    // Make non-invertible
    mat[(0, 0)] = 0.0;
    mat[(1, 0)] = 0.0;
    assert!(!inverse.set_inversed(&mat));
}
