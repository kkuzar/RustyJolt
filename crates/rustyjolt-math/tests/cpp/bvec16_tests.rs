// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::*;

const ONE_TO_16: [u8; 16] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16];

// CPP: BVec16Tests::TestBVec16Construct
#[test]
fn test_bvec16_construct() {
    let mut v = BVec16::new(ONE_TO_16);

    for i in 0..16 {
        assert_eq!(v[i], i as u8 + 1);
    }

    // Test == and != operators
    assert_eq!(v, BVec16::new(ONE_TO_16));
    assert_ne!(v, BVec16::new([1, 2, 3, 4, 5, 6, 7, 8, 10, 9, 11, 12, 13, 14, 15, 16]));

    // Check element modification
    assert_eq!(v[15], 16);
    v[15] = 17;
    assert_eq!(v[15], 17);
    assert_eq!(v, BVec16::new([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 17]));
}

// CPP: BVec16Tests::TestBVec16LoadByte16
#[test]
fn test_bvec16_load_byte16() {
    assert_eq!(BVec16::load_byte16(&ONE_TO_16), BVec16::new(ONE_TO_16));
}

// CPP: BVec16Tests::TestBVec16Zero
#[test]
fn test_bvec16_zero() {
    let v = BVec16::zero();

    for i in 0..16 {
        assert_eq!(v[i], 0);
    }
}

// CPP: BVec16Tests::TestBVec16Replicate
#[test]
fn test_bvec16_replicate() {
    assert_eq!(BVec16::replicate(2), BVec16::new([2; 16]));
}

// CPP: BVec16Tests::TestBVec16Comparisons
#[test]
fn test_bvec16_comparisons() {
    let eq =
        BVec16::equals(BVec16::new(ONE_TO_16), BVec16::new([6, 7, 3, 4, 5, 6, 7, 5, 9, 10, 11, 12, 13, 14, 15, 13]));
    assert_eq!(eq.get_trues(), 0b0111111101111100);
    assert!(eq.test_any_true());
    assert!(!eq.test_all_true());
}

// CPP: BVec16Tests::TestBVec16BitOps
#[test]
fn test_bvec16_bit_ops() {
    // Test all bit permutations
    let pattern = |p: [u8; 6]| BVec16::new(std::array::from_fn(|i| p[i % 6]));
    let v1 = pattern([0b011, 0b0110, 0b01100, 0b011000, 0b0110000, 0b01100000]);
    let v2 = pattern([0b101, 0b1010, 0b10100, 0b101000, 0b1010000, 0b10100000]);

    assert_eq!(BVec16::or(v1, v2), pattern([0b111, 0b1110, 0b11100, 0b111000, 0b1110000, 0b11100000]));
    assert_eq!(BVec16::xor(v1, v2), pattern([0b110, 0b1100, 0b11000, 0b110000, 0b1100000, 0b11000000]));
    assert_eq!(BVec16::and(v1, v2), pattern([0b001, 0b0010, 0b00100, 0b001000, 0b0010000, 0b00100000]));

    assert_eq!(BVec16::not(v1), pattern([0b11111100, 0b11111001, 0b11110011, 0b11100111, 0b11001111, 0b10011111]));
    assert_eq!(BVec16::not(v2), pattern([0b11111010, 0b11110101, 0b11101011, 0b11010111, 0b10101111, 0b01011111]));
}

// CPP: BVec16Tests::TestBVec16ToString
#[test]
fn test_bvec16_to_string() {
    let v = BVec16::new(ONE_TO_16);

    assert_eq!(v.to_string(), "1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16");
}
