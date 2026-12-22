// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_physics::SubShapeIDCreator;

/// Pushes ids (value, number of bits) and checks that they come out again.
fn test_push_pop(pairs: &[(u32, u32)]) {
    let mut creator = SubShapeIDCreator::default();
    let mut total_bits = 0;
    for &(value, num_bits) in pairs {
        creator = creator.push_id(value, num_bits);
        total_bits += num_bits;
    }
    assert_eq!(creator.get_num_bits_written(), total_bits);

    let mut id = creator.get_id();
    for &(expected, num_bits) in pairs {
        // This could also be true for a path of only 1 bits
        assert!(!id.is_empty());
        let (value, remainder) = id.pop_id(num_bits);
        assert_eq!(value, expected);
        id = remainder;
    }
    assert!(id.is_empty());
}

// CPP: SubShapeIDTest::SubShapeIDTest
#[test]
fn sub_shape_id_test() {
    // Some values
    test_push_pop(&[(0b110101010, 9), (0b0101010101, 10), (0b10110101010, 11)]);

    // Another pattern
    test_push_pop(&[(0b001010101, 9), (0b1010101010, 10), (0b01001010101, 11)]);

    // Up to 32 bits
    test_push_pop(&[(0b10, 2), (0b1110101010, 10), (0b0101010101, 10), (0b1010101010, 10)]);

    // Up to 32 bits with another pattern
    test_push_pop(&[(0b0001010101, 10), (0b1010101010, 10), (0b0101010101, 10), (0b01, 2)]);

    // 0 bits
    test_push_pop(&[(0b10, 2), (0b1110101010, 10), (0, 0), (0b0101010101, 10), (0, 0), (0b1010101010, 10)]);

    // 32 bits at once
    test_push_pop(&[(0b10101010101010101010101010101010, 32)]);

    // 32 bits at once with another pattern
    test_push_pop(&[(0b01010101010101010101010101010101, 32)]);
}

/// Undefined in C++: a shift of a `uint32` by 32.
#[test]
fn zero_bits_after_32_bits() {
    let full = SubShapeIDCreator::default().push_id(0x1234_5678, 32);
    let id = full.push_id(0, 0);
    assert_eq!((id.get_id(), id.get_num_bits_written()), (full.get_id(), 32));
}
