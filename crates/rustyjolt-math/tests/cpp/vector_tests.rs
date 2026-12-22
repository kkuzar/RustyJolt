// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::*;

// CPP: VectorTests::TestVectorEquals
#[test]
fn test_vector_equals() {
    let v1 = Vector([1.0, 2.0, 3.0]);
    let v2 = Vector([1.0, 2.0, 3.0]);
    let v3 = Vector([1.0, 5.0, 3.0]);

    assert!(v1 == v2);
    assert!(!(v1 != v2));
    assert!(v1 != v3);
    assert!(!(v1 == v3));
}

// CPP: VectorTests::TestVectorStream
#[test]
fn test_vector_stream() {
    let v1 = Vector([1.0, 2.0, 3.0]);

    assert_eq!(v1.to_string(), "[1, 2, 3]");
}

// CPP: VectorTests::TestVectorMultiplyFloat
#[test]
fn test_vector_multiply_float() {
    let v = Vector([1.0, 2.0, 3.0, 4.0, 5.0]);
    let v2 = v * 2.0;
    assert_eq!(v2[0], 2.0);
    assert_eq!(v2[1], 4.0);
    assert_eq!(v2[2], 6.0);
    assert_eq!(v2[3], 8.0);
    assert_eq!(v2[4], 10.0);
}

// CPP: VectorTests::TestVectorAdd
#[test]
fn test_vector_add() {
    let mut v1 = Vector::<5>::zero();
    let mut v2 = Vector::<5>::zero();
    v1[0] = 1.0;
    v2[0] = 2.0;
    v1[4] = 5.0;
    let v3 = v1 + v2;
    assert_eq!(v3[0], 3.0);
    assert_eq!(v3[1], 0.0);
    assert_eq!(v3[2], 0.0);
    assert_eq!(v3[3], 0.0);
    assert_eq!(v3[4], 5.0);
}

// CPP: VectorTests::TestVectorNegate
#[test]
fn test_vector_negate() {
    let v = Vector([1.0, 2.0, 3.0, 4.0, 5.0]);
    let v2 = -v;
    assert_eq!(v2[0], -1.0);
    assert_eq!(v2[1], -2.0);
    assert_eq!(v2[2], -3.0);
    assert_eq!(v2[3], -4.0);
    assert_eq!(v2[4], -5.0);
}

// CPP: VectorTests::TestVectorLength
#[test]
fn test_vector_length() {
    let v = Vector([1.0, 2.0, 3.0, 4.0, 5.0]);
    assert_eq!(v.length_sq(), (1 + 4 + 9 + 16 + 25) as f32);
}
