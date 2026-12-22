// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::*;
use rustyjolt_math::*;
use std::hint::black_box;

// CPP: MathTests::TestCountTrailingZeros
#[test]
fn test_count_trailing_zeros() {
    assert_eq!(0_u32.trailing_zeros(), 32);
    for i in 0..32 {
        assert_eq!((1_u32 << i).trailing_zeros(), i);
    }
}

// CPP: MathTests::TestCountLeadingZeros
#[test]
fn test_count_leading_zeros() {
    assert_eq!(0_u32.leading_zeros(), 32);
    for i in 0..32 {
        assert_eq!((1_u32 << i).leading_zeros(), 31 - i);
    }
}

// CPP: MathTests::TestCountBits
#[test]
fn test_count_bits() {
    assert_eq!(0_u32.count_ones(), 0);
    assert_eq!(0b10000000000000000000000000000000_u32.count_ones(), 1);
    assert_eq!(0b00000000000000000000000000000001_u32.count_ones(), 1);
    assert_eq!(0b10000000000000001000000000000000_u32.count_ones(), 2);
    assert_eq!(0b00000000000000010000000000000001_u32.count_ones(), 2);
    assert_eq!(0b10000000100000001000000010000000_u32.count_ones(), 4);
    assert_eq!(0b00000001000000010000000100000001_u32.count_ones(), 4);
    assert_eq!(0b10001000100010001000100010001000_u32.count_ones(), 8);
    assert_eq!(0b00010001000100010001000100010001_u32.count_ones(), 8);
    assert_eq!(0b10101010101010101010101010101010_u32.count_ones(), 16);
    assert_eq!(0b01010101010101010101010101010101_u32.count_ones(), 16);
    assert_eq!(0b11111111111111111111111111111111_u32.count_ones(), 32);
}

// CPP: MathTests::TestNextPowerOf2
#[test]
fn test_next_power_of2() {
    assert_eq!(0_u32.next_power_of_two(), 1);

    for i in 0..31 {
        let pow = 1_u32 << i;
        if pow > 2 {
            assert_eq!((pow - 1).next_power_of_two(), pow);
        }
        assert_eq!(pow.next_power_of_two(), pow);
        assert_eq!((pow + 1).next_power_of_two(), pow << 1);
    }

    assert_eq!((0x8000000_u32 - 1).next_power_of_two(), 0x8000000);
    assert_eq!(0x8000000_u32.next_power_of_two(), 0x8000000);
}

// CPP: MathTests::TestCenterAngleAroundZero
#[test]
fn test_center_angle_around_zero() {
    for i in (0..10).step_by(2) {
        let i = i as f32;
        assert_approx!(center_angle_around_zero(i * JPH_PI), 0.0, 1.0e-5);
        assert_approx!(center_angle_around_zero((0.5 + i) * JPH_PI), 0.5 * JPH_PI, 1.0e-5);
        assert_approx!(center_angle_around_zero((1.5 + i) * JPH_PI), -0.5 * JPH_PI, 1.0e-5);
        assert_approx!(center_angle_around_zero(-(0.5 + i) * JPH_PI), -0.5 * JPH_PI, 1.0e-5);
        assert_approx!(center_angle_around_zero(-(1.5 + i) * JPH_PI), 0.5 * JPH_PI, 1.0e-5);
        assert_approx!(center_angle_around_zero(-(0.99 + i) * JPH_PI), -0.99 * JPH_PI, 1.0e-5);
        assert_approx!(center_angle_around_zero((0.99 + i) * JPH_PI), 0.99 * JPH_PI, 1.0e-5);
    }
}

// CPP: MathTests::TestIsPowerOf2
#[test]
fn test_is_power_of2() {
    for _ in 0..63 {
        // As in C++, which does not shift by the loop variable
        assert!((1_u64 << 1).is_power_of_two());
    }
    assert!(!(-2_i32 as u32).is_power_of_two());
    assert!(!0_u32.is_power_of_two());
    assert!(!3_u32.is_power_of_two());
    assert!(!5_u32.is_power_of_two());
    assert!(!15_u32.is_power_of_two());
    assert!(!17_u32.is_power_of_two());
    assert!(!65535_u32.is_power_of_two());
    assert!(!65537_u32.is_power_of_two());
}

// CPP: MathTests::TestFindRoot
#[test]
fn test_find_root() {
    // Quadratic, 2 solutions
    assert_eq!(find_root(2.0, 8.0, 6.0), (2, -3.0, -1.0));

    // Quadratic without b term, 2 solutions
    assert_eq!(find_root(2.0, 0.0, -8.0), (2, -2.0, 2.0));

    // Quadratic with a repeated root
    assert_eq!(find_root(1.0, -2.0, 1.0), (1, 1.0, 1.0));

    // Quadratic without solution
    assert_eq!(find_root(2.0, 1.0, 8.0).0, 0);

    // Linear
    assert_eq!(find_root(0.0, 8.0, 4.0), (1, -0.5, -0.5));

    // Constant
    assert_eq!(find_root(0.0, 0.0, 0.0), (1, 0.0, 0.0));

    // Constant, no solution
    assert_eq!(find_root(0.0, 0.0, 1.0).0, 0);
}

// CPP: MathTests::TestDifferenceOfProducts
#[test]
fn test_difference_of_products() {
    // `black_box` keeps the compiler from doing the calculation at compile time
    let [a, b, c, d] = black_box([33962.035_f32, -30438.8, 41563.4, -24871.969]);
    let result = difference_of_products(a, b, c, d);
    let expected = f64::from(a) * f64::from(b) - f64::from(c) * f64::from(d);
    assert_eq!(expected, -75.165603637695312);
    // The products are in the order of 10^9, so the subtraction loses a lot of precision without fused multiply-add
    assert_eq!(result, -128.0);
}

// CPP: MathTests::TestMulRSqrtApproximate
#[test]
fn test_mul_r_sqrt_approximate() {
    let mut y = f32::MIN_POSITIVE;
    while y < 1.0e10 {
        let result = mul_rsqrt_approximate(5.0, y);
        let expected = 5.0 / y.sqrt();
        assert_approx!(expected, result, expected * 3.0e-7); // about 22 bits of precision
        y *= 1.5;
    }
}
