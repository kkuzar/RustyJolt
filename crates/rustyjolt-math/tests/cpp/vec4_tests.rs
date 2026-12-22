// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::*;
use rustyjolt_math::*;
use rustyjolt_testkit::Random;
use std::hint::black_box;

/// Intermediate values for the accuracy tests.
const STEPS: Vec4 = Vec4::new(0.0e-4, 2.5e-4, 5.0e-4, 7.5e-4);

// CPP: Vec4Tests::TestVec4Construct
#[test]
fn test_vec4_construct() {
    let v = Vec4::new(1.0, 2.0, 3.0, 4.0);

    // Test component access
    assert_eq!(v.get_x(), 1.0);
    assert_eq!(v.get_y(), 2.0);
    assert_eq!(v.get_z(), 3.0);
    assert_eq!(v.get_w(), 4.0);

    // Test component access by [] operators
    assert_eq!(v[0], 1.0);
    assert_eq!(v[1], 2.0);
    assert_eq!(v[2], 3.0);
    assert_eq!(v[3], 4.0);

    // Test == and != operators
    assert_eq!(v, Vec4::new(1.0, 2.0, 3.0, 4.0));
    assert_ne!(v, Vec4::new(1.0, 2.0, 4.0, 3.0));
}

// CPP: Vec4Tests::TestVec4LoadStoreFloat4
#[test]
fn test_vec4_load_store_float4() {
    // One function stands for the aligned and the unaligned load.
    let f4 = Float4::new(1.0, 2.0, 3.0, 4.0);
    assert_eq!(Vec4::from(f4), Vec4::new(1.0, 2.0, 3.0, 4.0));

    let f4_out = Vec4::new(1.0, 2.0, 3.0, 4.0).store_float4();
    assert_eq!(f4_out[0], 1.0);
    assert_eq!(f4_out[1], 2.0);
    assert_eq!(f4_out[2], 3.0);
    assert_eq!(f4_out[3], 4.0);

    let mut sf = [0.0; 20];
    (sf[2], sf[6], sf[16], sf[18]) = (1.0, 2.0, 3.0, 4.0);
    assert_eq!(Vec4::gather_float4::<8>(&sf, UVec4::new(1, 3, 8, 9)), Vec4::new(1.0, 2.0, 3.0, 4.0));
}

// CPP: Vec4Tests::TestVec4ConstructVec3
#[test]
fn test_vec4_construct_vec3() {
    let v3 = Vec3::new(1.0, 2.0, 3.0);
    assert_eq!(Vec4::from_vec3(v3, 4.0), Vec4::new(1.0, 2.0, 3.0, 4.0));
}

// CPP: Vec4Tests::TestVec4Zero
#[test]
fn test_vec4_zero() {
    let v = Vec4::zero();

    assert_eq!(v.get_x(), 0.0);
    assert_eq!(v.get_y(), 0.0);
    assert_eq!(v.get_z(), 0.0);
    assert_eq!(v.get_w(), 0.0);
}

// CPP: Vec4Tests::TestVec4NaN
#[test]
fn test_vec4_nan() {
    let mut v = Vec4::nan();

    assert!(v.get_x().is_nan());
    assert!(v.get_y().is_nan());
    assert!(v.get_z().is_nan());
    assert!(v.get_w().is_nan());
    assert!(v.is_nan());

    v.set_x(0.0);
    assert!(v.is_nan());
    v.set_y(0.0);
    assert!(v.is_nan());
    v.set_z(0.0);
    assert!(v.is_nan());
    v.set_w(0.0);
    assert!(!v.is_nan());
}

// CPP: Vec4Tests::TestVec4Replicate
#[test]
fn test_vec4_replicate() {
    assert_eq!(Vec4::replicate(2.0), Vec4::new(2.0, 2.0, 2.0, 2.0));
}

// CPP: Vec4Tests::TestVec4MinMax
#[test]
fn test_vec4_min_max() {
    let v1 = Vec4::new(1.0, 6.0, 3.0, 8.0);
    let v2 = Vec4::new(5.0, 2.0, 7.0, 4.0);
    let v3 = Vec4::new(5.0, 7.0, 2.0, 4.0);
    let v4 = Vec4::new(7.0, 5.0, 4.0, 2.0);

    assert_eq!(Vec4::min(v1, v2), Vec4::new(1.0, 2.0, 3.0, 4.0));
    assert_eq!(Vec4::max(v1, v2), Vec4::new(5.0, 6.0, 7.0, 8.0));

    assert_eq!(v1.reduce_min(), 1.0);
    assert_eq!(v1.reduce_max(), 8.0);
    assert_eq!(v2.reduce_min(), 2.0);
    assert_eq!(v2.reduce_max(), 7.0);

    assert_eq!(v1.get_lowest_component_index(), 0);
    assert_eq!(v1.get_highest_component_index(), 3);
    assert_eq!(v2.get_lowest_component_index(), 1);
    assert_eq!(v2.get_highest_component_index(), 2);
    assert_eq!(v3.get_lowest_component_index(), 2);
    assert_eq!(v3.get_highest_component_index(), 1);
    assert_eq!(v4.get_lowest_component_index(), 3);
    assert_eq!(v4.get_highest_component_index(), 0);
}

// CPP: Vec4Tests::TestVec4ReduceSum
#[test]
fn test_vec4_reduce_sum() {
    let v1 = Vec4::new(1.0, 6.0, 3.0, 8.0);
    let v2 = Vec4::new(-5.0, 2.0, -7.0, 4.0);

    assert_eq!(v1.reduce_sum(), 1.0 + 6.0 + 3.0 + 8.0);
    assert_eq!(v2.reduce_sum(), -5.0 + 2.0 - 7.0 + 4.0);
    // Test handling of -0.0f
    assert_eq!(f32::to_bits(Vec4::new(-0.0, -0.0, -0.0, -0.0).reduce_sum()), 0x80000000);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, -0.0, -0.0, 0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, -0.0, 0.0, -0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, -0.0, 0.0, 0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, 0.0, -0.0, -0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, 0.0, -0.0, 0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, 0.0, 0.0, -0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, 0.0, 0.0, 0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, -0.0, -0.0, -0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, -0.0, -0.0, 0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, -0.0, 0.0, -0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, -0.0, 0.0, 0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, 0.0, -0.0, -0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, 0.0, -0.0, 0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, 0.0, 0.0, -0.0).reduce_sum()), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, 0.0, 0.0, 0.0).reduce_sum()), 0);
}

// CPP: Vec4Tests::TestVec4Clamp
#[test]
fn test_vec4_clamp() {
    let v1 = Vec4::new(1.0, 2.0, 3.0, 4.0);
    let v2 = Vec4::new(5.0, 6.0, 7.0, 8.0);
    let v = Vec4::new(-1.0, 3.0, 9.0, -11.0);

    assert_eq!(Vec4::clamp(v, v1, v2), Vec4::new(1.0, 3.0, 7.0, 4.0));
}

// CPP: Vec4Tests::TestVec4Comparisons
#[test]
fn test_vec4_comparisons() {
    assert_eq!(
        Vec4::equals(Vec4::new(1.0, 2.0, 3.0, 4.0), Vec4::new(2.0, 1.0, 3.0, 4.0)),
        UVec4::new(0, 0, 0xffffffff, 0xffffffff)
    );
    assert_eq!(
        Vec4::less(Vec4::new(1.0, 2.0, 3.0, 4.0), Vec4::new(2.0, 1.0, 3.0, 4.0)),
        UVec4::new(0xffffffff, 0, 0, 0)
    );
    assert_eq!(
        Vec4::less_or_equal(Vec4::new(1.0, 2.0, 3.0, 4.0), Vec4::new(2.0, 1.0, 3.0, 4.0)),
        UVec4::new(0xffffffff, 0, 0xffffffff, 0xffffffff)
    );
    assert_eq!(
        Vec4::greater(Vec4::new(1.0, 2.0, 3.0, 4.0), Vec4::new(2.0, 1.0, 3.0, 4.0)),
        UVec4::new(0, 0xffffffff, 0, 0)
    );
    assert_eq!(
        Vec4::greater_or_equal(Vec4::new(1.0, 2.0, 3.0, 4.0), Vec4::new(2.0, 1.0, 3.0, 4.0)),
        UVec4::new(0, 0xffffffff, 0xffffffff, 0xffffffff)
    );
}

// CPP: Vec4Tests::TestVec4FMA
#[test]
fn test_vec4_fma() {
    assert_eq!(
        Vec4::fused_multiply_add(
            Vec4::new(1.0, 2.0, 3.0, 4.0),
            Vec4::new(5.0, 6.0, 7.0, 8.0),
            Vec4::new(9.0, 10.0, 11.0, 12.0)
        ),
        Vec4::new(1.0 * 5.0 + 9.0, 2.0 * 6.0 + 10.0, 3.0 * 7.0 + 11.0, 4.0 * 8.0 + 12.0)
    );
}

// CPP: Vec4Tests::TestVec4Select
#[test]
fn test_vec4_select() {
    assert_eq!(
        Vec4::select(
            Vec4::new(1.0, 2.0, 3.0, 4.0),
            Vec4::new(5.0, 6.0, 7.0, 8.0),
            UVec4::new(0x80000000, 0, 0x80000000, 0)
        ),
        Vec4::new(5.0, 2.0, 7.0, 4.0)
    );
    assert_eq!(
        Vec4::select(
            Vec4::new(1.0, 2.0, 3.0, 4.0),
            Vec4::new(5.0, 6.0, 7.0, 8.0),
            UVec4::new(0, 0x80000000, 0, 0x80000000)
        ),
        Vec4::new(1.0, 6.0, 3.0, 8.0)
    );
    assert_eq!(
        Vec4::select(
            Vec4::new(1.0, 2.0, 3.0, 4.0),
            Vec4::new(5.0, 6.0, 7.0, 8.0),
            UVec4::new(0xffffffff, 0x7fffffff, 0xffffffff, 0x7fffffff)
        ),
        Vec4::new(5.0, 2.0, 7.0, 4.0)
    );
    assert_eq!(
        Vec4::select(
            Vec4::new(1.0, 2.0, 3.0, 4.0),
            Vec4::new(5.0, 6.0, 7.0, 8.0),
            UVec4::new(0x7fffffff, 0xffffffff, 0x7fffffff, 0xffffffff)
        ),
        Vec4::new(1.0, 6.0, 3.0, 8.0)
    );
}

// CPP: Vec4Tests::TestVec4BitOps
#[test]
fn test_vec4_bit_ops() {
    // Test all bit permutations
    let v1 = UVec4::new(0b0011, 0b00110, 0b001100, 0b0011000).reinterpret_as_float();
    let v2 = UVec4::new(0b0101, 0b01010, 0b010100, 0b0101000).reinterpret_as_float();

    assert_eq!(Vec4::or(v1, v2), UVec4::new(0b0111, 0b01110, 0b011100, 0b0111000).reinterpret_as_float());
    assert_eq!(Vec4::xor(v1, v2), UVec4::new(0b0110, 0b01100, 0b011000, 0b0110000).reinterpret_as_float());
    assert_eq!(Vec4::and(v1, v2), UVec4::new(0b0001, 0b00010, 0b000100, 0b0001000).reinterpret_as_float());
}

// CPP: Vec4Tests::TestVec4Close
#[test]
fn test_vec4_close() {
    assert!(Vec4::new(1.0, 2.0, 3.0, 4.0).is_close(Vec4::new(1.001, 2.001, 3.001, 4.001), 1.0e-4));
    assert!(!Vec4::new(1.0, 2.0, 3.0, 4.0).is_close(Vec4::new(1.001, 2.001, 3.001, 4.001), 1.0e-6));

    assert!(Vec4::new(1.001, 0.0, 0.0, 0.0).is_normalized(1.0e-2));
    assert!(!Vec4::new(0.0, 1.001, 0.0, 0.0).is_normalized(1.0e-4));

    assert!(Vec4::new(-1.0e-7, 1.0e-7, 1.0e-8, -1.0e-8).is_near_zero(1.0e-12));
    assert!(!Vec4::new(-1.0e-7, 1.0e-7, -1.0e-5, 1.0e-5).is_near_zero(1.0e-12));
}

// CPP: Vec4Tests::TestVec4Operators
#[test]
fn test_vec4_operators() {
    assert_eq!(-Vec4::new(1.0, 2.0, 3.0, 4.0), Vec4::new(-1.0, -2.0, -3.0, -4.0));

    let neg_zero = -Vec4::zero();
    assert_eq!(neg_zero, Vec4::zero());
    // When cross platform deterministic, we want to make sure that -0 is represented as 0
    let neg_zero_bin = neg_zero.reinterpret_as_int();
    assert_eq!(neg_zero_bin.get_x(), 0);
    assert_eq!(neg_zero_bin.get_y(), 0);
    assert_eq!(neg_zero_bin.get_z(), 0);
    assert_eq!(neg_zero_bin.get_w(), 0);

    assert_eq!(Vec4::new(1.0, 2.0, 3.0, 4.0) + Vec4::new(5.0, 6.0, 7.0, 8.0), Vec4::new(6.0, 8.0, 10.0, 12.0));
    assert_eq!(Vec4::new(1.0, 2.0, 3.0, 4.0) - Vec4::new(8.0, 7.0, 6.0, 5.0), Vec4::new(-7.0, -5.0, -3.0, -1.0));

    assert_eq!(Vec4::new(1.0, 2.0, 3.0, 4.0) * Vec4::new(5.0, 6.0, 7.0, 8.0), Vec4::new(5.0, 12.0, 21.0, 32.0));
    assert_eq!(Vec4::new(1.0, 2.0, 3.0, 4.0) * 2.0, Vec4::new(2.0, 4.0, 6.0, 8.0));
    assert_eq!(4.0 * Vec4::new(1.0, 2.0, 3.0, 4.0), Vec4::new(4.0, 8.0, 12.0, 16.0));

    assert_eq!(Vec4::new(1.0, 2.0, 3.0, 4.0) / 2.0, Vec4::new(0.5, 1.0, 1.5, 2.0));
    assert_eq!(Vec4::new(1.0, 2.0, 3.0, 4.0) / Vec4::new(2.0, 8.0, 24.0, 64.0), Vec4::new(0.5, 0.25, 0.125, 0.0625));

    let mut v = Vec4::new(1.0, 2.0, 3.0, 4.0);
    v *= Vec4::new(5.0, 6.0, 7.0, 8.0);
    assert_eq!(v, Vec4::new(5.0, 12.0, 21.0, 32.0));
    v *= 2.0;
    assert_eq!(v, Vec4::new(10.0, 24.0, 42.0, 64.0));
    v /= 2.0;
    assert_eq!(v, Vec4::new(5.0, 12.0, 21.0, 32.0));
    v += Vec4::new(1.0, 2.0, 3.0, 4.0);
    assert_eq!(v, Vec4::new(6.0, 14.0, 24.0, 36.0));

    assert_eq!(Vec4::new(2.0, 4.0, 8.0, 16.0).reciprocal(), Vec4::new(0.5, 0.25, 0.125, 0.0625));
}

// CPP: Vec4Tests::TestVec4Swizzle
#[test]
fn test_vec4_swizzle() {
    let v = Vec4::new(1.0, 2.0, 3.0, 4.0);

    assert_eq!(v.splat_x(), Vec4::replicate(1.0));
    assert_eq!(v.splat_y(), Vec4::replicate(2.0));
    assert_eq!(v.splat_z(), Vec4::replicate(3.0));
    assert_eq!(v.splat_w(), Vec4::replicate(4.0));

    assert_eq!(v.splat_x3(), Vec3::replicate(1.0));
    assert_eq!(v.splat_y3(), Vec3::replicate(2.0));
    assert_eq!(v.splat_z3(), Vec3::replicate(3.0));
    assert_eq!(v.splat_w3(), Vec3::replicate(4.0));

    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(1.0, 1.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(1.0, 1.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(1.0, 1.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(1.0, 1.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(1.0, 1.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(1.0, 1.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(1.0, 1.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(1.0, 1.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(1.0, 1.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(1.0, 1.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(1.0, 1.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(1.0, 1.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(1.0, 1.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(1.0, 1.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(1.0, 1.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_X, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(1.0, 1.0, 4.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(1.0, 2.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(1.0, 2.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(1.0, 2.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(1.0, 2.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(1.0, 2.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(1.0, 2.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(1.0, 2.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(1.0, 2.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(1.0, 2.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(1.0, 2.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(1.0, 2.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(1.0, 2.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(1.0, 2.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(1.0, 2.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(1.0, 2.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(1.0, 2.0, 4.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(1.0, 3.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(1.0, 3.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(1.0, 3.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(1.0, 3.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(1.0, 3.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(1.0, 3.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(1.0, 3.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(1.0, 3.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(1.0, 3.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(1.0, 3.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(1.0, 3.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(1.0, 3.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(1.0, 3.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(1.0, 3.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(1.0, 3.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(1.0, 3.0, 4.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(1.0, 4.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(1.0, 4.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(1.0, 4.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(1.0, 4.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(1.0, 4.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(1.0, 4.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(1.0, 4.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(1.0, 4.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(1.0, 4.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(1.0, 4.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(1.0, 4.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(1.0, 4.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(1.0, 4.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(1.0, 4.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(1.0, 4.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_X, SWIZZLE_W, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(1.0, 4.0, 4.0, 4.0));

    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(2.0, 1.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(2.0, 1.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(2.0, 1.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(2.0, 1.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(2.0, 1.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(2.0, 1.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(2.0, 1.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(2.0, 1.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(2.0, 1.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(2.0, 1.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(2.0, 1.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(2.0, 1.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(2.0, 1.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(2.0, 1.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(2.0, 1.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(2.0, 1.0, 4.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(2.0, 2.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(2.0, 2.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(2.0, 2.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(2.0, 2.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(2.0, 2.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(2.0, 2.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(2.0, 2.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(2.0, 2.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(2.0, 2.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(2.0, 2.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(2.0, 2.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(2.0, 2.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(2.0, 2.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(2.0, 2.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(2.0, 2.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(2.0, 2.0, 4.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(2.0, 3.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(2.0, 3.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(2.0, 3.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(2.0, 3.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(2.0, 3.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(2.0, 3.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(2.0, 3.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(2.0, 3.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(2.0, 3.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(2.0, 3.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(2.0, 3.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(2.0, 3.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(2.0, 3.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(2.0, 3.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(2.0, 3.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(2.0, 3.0, 4.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(2.0, 4.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(2.0, 4.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(2.0, 4.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(2.0, 4.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(2.0, 4.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(2.0, 4.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(2.0, 4.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(2.0, 4.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(2.0, 4.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(2.0, 4.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(2.0, 4.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(2.0, 4.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(2.0, 4.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(2.0, 4.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(2.0, 4.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(2.0, 4.0, 4.0, 4.0));

    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(3.0, 1.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(3.0, 1.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(3.0, 1.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(3.0, 1.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(3.0, 1.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(3.0, 1.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(3.0, 1.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(3.0, 1.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(3.0, 1.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(3.0, 1.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(3.0, 1.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(3.0, 1.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(3.0, 1.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(3.0, 1.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(3.0, 1.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(3.0, 1.0, 4.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(3.0, 2.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(3.0, 2.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(3.0, 2.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(3.0, 2.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(3.0, 2.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(3.0, 2.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(3.0, 2.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(3.0, 2.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(3.0, 2.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(3.0, 2.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(3.0, 2.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(3.0, 2.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(3.0, 2.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(3.0, 2.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(3.0, 2.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(3.0, 2.0, 4.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(3.0, 3.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(3.0, 3.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(3.0, 3.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(3.0, 3.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(3.0, 3.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(3.0, 3.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(3.0, 3.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(3.0, 3.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(3.0, 3.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(3.0, 3.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(3.0, 3.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(3.0, 3.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(3.0, 3.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(3.0, 3.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(3.0, 3.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(3.0, 3.0, 4.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(3.0, 4.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(3.0, 4.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(3.0, 4.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(3.0, 4.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(3.0, 4.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(3.0, 4.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(3.0, 4.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(3.0, 4.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(3.0, 4.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(3.0, 4.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(3.0, 4.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(3.0, 4.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(3.0, 4.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(3.0, 4.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(3.0, 4.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(3.0, 4.0, 4.0, 4.0));

    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(4.0, 1.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(4.0, 1.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(4.0, 1.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(4.0, 1.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(4.0, 1.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(4.0, 1.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(4.0, 1.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(4.0, 1.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(4.0, 1.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(4.0, 1.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(4.0, 1.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(4.0, 1.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(4.0, 1.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(4.0, 1.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(4.0, 1.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_X, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(4.0, 1.0, 4.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(4.0, 2.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(4.0, 2.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(4.0, 2.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(4.0, 2.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(4.0, 2.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(4.0, 2.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(4.0, 2.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(4.0, 2.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(4.0, 2.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(4.0, 2.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(4.0, 2.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(4.0, 2.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(4.0, 2.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(4.0, 2.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(4.0, 2.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(4.0, 2.0, 4.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(4.0, 3.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(4.0, 3.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(4.0, 3.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(4.0, 3.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(4.0, 3.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(4.0, 3.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(4.0, 3.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(4.0, 3.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(4.0, 3.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(4.0, 3.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(4.0, 3.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(4.0, 3.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(4.0, 3.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(4.0, 3.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(4.0, 3.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(4.0, 3.0, 4.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_X, SWIZZLE_X>(), Vec4::new(4.0, 4.0, 1.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y>(), Vec4::new(4.0, 4.0, 1.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z>(), Vec4::new(4.0, 4.0, 1.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_X, SWIZZLE_W>(), Vec4::new(4.0, 4.0, 1.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X>(), Vec4::new(4.0, 4.0, 2.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y>(), Vec4::new(4.0, 4.0, 2.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z>(), Vec4::new(4.0, 4.0, 2.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W>(), Vec4::new(4.0, 4.0, 2.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X>(), Vec4::new(4.0, 4.0, 3.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y>(), Vec4::new(4.0, 4.0, 3.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z>(), Vec4::new(4.0, 4.0, 3.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W>(), Vec4::new(4.0, 4.0, 3.0, 4.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_W, SWIZZLE_X>(), Vec4::new(4.0, 4.0, 4.0, 1.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y>(), Vec4::new(4.0, 4.0, 4.0, 2.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z>(), Vec4::new(4.0, 4.0, 4.0, 3.0));
    assert_eq!(v.swizzle::<SWIZZLE_W, SWIZZLE_W, SWIZZLE_W, SWIZZLE_W>(), Vec4::new(4.0, 4.0, 4.0, 4.0));
}

// CPP: Vec4Tests::TestVec4Abs
#[test]
fn test_vec4_abs() {
    assert_eq!(Vec4::new(1.0, -2.0, 3.0, -4.0).abs(), Vec4::new(1.0, 2.0, 3.0, 4.0));
    assert_eq!(Vec4::new(-1.0, 2.0, -3.0, 4.0).abs(), Vec4::new(1.0, 2.0, 3.0, 4.0));
}

// CPP: Vec4Tests::TestVec4Dot
#[test]
fn test_vec4_dot() {
    assert_eq!(
        Vec4::new(1.0, 2.0, 3.0, 4.0).dot(Vec4::new(5.0, 6.0, 7.0, 8.0)),
        (1.0 * 5.0 + 2.0 * 6.0 + 3.0 * 7.0 + 4.0 * 8.0)
    );
    assert_eq!(
        Vec4::new(1.0, 2.0, 3.0, 4.0).dot_v(Vec4::new(5.0, 6.0, 7.0, 8.0)),
        Vec4::replicate(1.0 * 5.0 + 2.0 * 6.0 + 3.0 * 7.0 + 4.0 * 8.0)
    );
    // Test handling of -0.0f
    assert_eq!(f32::to_bits(Vec4::new(-0.0, -0.0, -0.0, -0.0).dot(Vec4::replicate(1.0))), 0x80000000);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, -0.0, -0.0, 0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, -0.0, 0.0, -0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, -0.0, 0.0, 0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, 0.0, -0.0, -0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, 0.0, -0.0, 0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, 0.0, 0.0, -0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(-0.0, 0.0, 0.0, 0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, -0.0, -0.0, -0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, -0.0, -0.0, 0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, -0.0, 0.0, -0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, -0.0, 0.0, 0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, 0.0, -0.0, -0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, 0.0, -0.0, 0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, 0.0, 0.0, -0.0).dot(Vec4::replicate(1.0))), 0);
    assert_eq!(f32::to_bits(Vec4::new(0.0, 0.0, 0.0, 0.0).dot(Vec4::replicate(1.0))), 0);
}

// CPP: Vec4Tests::TestVec4Length
#[test]
fn test_vec4_length() {
    assert_eq!(Vec4::new(1.0, 2.0, 3.0, 4.0).length_sq(), (1.0 + 4.0 + 9.0 + 16.0));
    assert_eq!(Vec4::new(1.0, 2.0, 3.0, 4.0).length(), (1.0 + 4.0 + 9.0 + 16.0_f32).sqrt());
}

// CPP: Vec4Tests::TestVec4Sqrt
#[test]
fn test_vec4_sqrt() {
    assert_approx!(
        Vec4::new(13.0, 15.0, 17.0, 19.0).sqrt(),
        Vec4::new(13.0_f32.sqrt(), 15.0_f32.sqrt(), 17.0_f32.sqrt(), 19.0_f32.sqrt())
    );
}

// CPP: Vec4Tests::TestVec4Normalize
#[test]
fn test_vec4_normalize() {
    assert_eq!(Vec4::new(1.0, 2.0, 3.0, 4.0).normalized(), Vec4::new(1.0, 2.0, 3.0, 4.0) / 30.0_f32.sqrt());
}

// CPP: Vec4Tests::TestVec4Cast
#[test]
fn test_vec4_cast() {
    assert_eq!(Vec4::new(1.0, 2.0, 3.0, 4.0).to_int(), UVec4::new(1, 2, 3, 4));
    assert_eq!(
        Vec4::new(1.0, 2.0, 3.0, 4.0).reinterpret_as_int(),
        UVec4::new(0x3f800000, 0x40000000, 0x40400000, 0x40800000)
    );
}

// CPP: Vec4Tests::TestVec4Sign
#[test]
fn test_vec4_sign() {
    assert_eq!(Vec4::new(1.2345, -6.7891, 0.0, 1.0).get_sign(), Vec4::new(1.0, -1.0, 1.0, 1.0));
    assert_eq!(Vec4::new(0.0, 2.3456, -7.8912, -1.0).get_sign(), Vec4::new(1.0, 1.0, -1.0, -1.0));
    // -0.0f
    let neg_zero_u32 = black_box(0x80000000_u32);
    let neg_zero: f32 = f32::from_bits(neg_zero_u32);
    assert_eq!(Vec4::new(neg_zero, 0.0, neg_zero, 0.0).get_sign(), Vec4::new(-1.0, 1.0, -1.0, 1.0));
    assert_eq!(Vec4::new(1.0, -1.0, 1.0, -1.0).get_sign(), Vec4::new(1.0, -1.0, 1.0, -1.0));
    // FLT_TRUE_MIN
    let pos_zero_u32 = black_box(0x00000001_u32);
    let denormal: f32 = f32::from_bits(pos_zero_u32);
    assert_eq!(Vec4::new(denormal, -denormal, denormal, -denormal).get_sign(), Vec4::new(1.0, -1.0, 1.0, -1.0));
    assert_eq!(
        Vec4::new(f32::INFINITY, -f32::INFINITY, f32::INFINITY, -f32::INFINITY).get_sign(),
        Vec4::new(1.0, -1.0, 1.0, -1.0)
    );
}

// CPP: Vec4Tests::TestVec4FlipSign
#[test]
fn test_vec4_flip_sign() {
    let v = Vec4::new(1.0, 2.0, 3.0, 4.0);
    assert_eq!(v.flip_sign::<-1, 1, 1, 1>(), Vec4::new(-1.0, 2.0, 3.0, 4.0));
    assert_eq!(v.flip_sign::<1, -1, 1, 1>(), Vec4::new(1.0, -2.0, 3.0, 4.0));
    assert_eq!(v.flip_sign::<1, 1, -1, 1>(), Vec4::new(1.0, 2.0, -3.0, 4.0));
    assert_eq!(v.flip_sign::<1, 1, 1, -1>(), Vec4::new(1.0, 2.0, 3.0, -4.0));
}

// CPP: Vec4Tests::TestVec4SignBit
#[test]
fn test_vec4_sign_bit() {
    assert_eq!(Vec4::new(2.0, -3.0, 4.0, -5.0).get_sign_bits(), 0b1010);
    assert_eq!(Vec4::new(-2.0, 3.0, -4.0, 5.0).get_sign_bits(), 0b0101);
}

// CPP: Vec4Tests::TestVec4Sort
#[test]
fn test_vec4_sort() {
    for i in 0..4 {
        for j in (0..4).filter(|&j| j != i) {
            for k in (0..4).filter(|&k| k != i && k != j) {
                for l in (0..4).filter(|&l| l != i && l != j && l != k) {
                    let mut v1 = Vec4::new(i as f32, j as f32, k as f32, l as f32);
                    let mut v2 = v1;
                    let mut idx1 = UVec4::new(i + 4, j + 4, k + 4, l + 4);
                    let mut idx2 = idx1;
                    Vec4::sort4(&mut v1, &mut idx1);
                    Vec4::sort4_reverse(&mut v2, &mut idx2);
                    for m in 0..4 {
                        assert_eq!(v1[m], m as f32);
                        assert_eq!(v2[m], (3 - m) as f32);
                        assert_eq!(idx1[m], m as u32 + 4);
                        assert_eq!(idx2[m], 3 - m as u32 + 4);
                    }
                }
            }
        }
    }
}

// CPP: Vec4Tests::TestVec4SinCos
#[test]
fn test_vec4_sin_cos() {
    // Check edge cases
    let (vs, vc) = Vec4::new(0.0, 0.5 * JPH_PI, JPH_PI, -0.5 * JPH_PI).sin_cos();
    assert!(vs.is_close(Vec4::new(0.0, 1.0, 0.0, -1.0), 1.0e-7));
    assert!(vc.is_close(Vec4::new(1.0, 0.0, -1.0, 0.0), 1.0e-7));

    let (mut ms, mut mc) = (0.0, 0.0);
    let mut x: f32 = -100.0 * JPH_PI;
    while x < 100.0 * JPH_PI {
        // Create a vector with intermediate values
        let xv = Vec4::replicate(x) + STEPS;
        let (vs, vc) = xv.sin_cos();
        for i in 0..4 {
            ms = max(ms, (f64::from(vs[i]) - reference::sin(f64::from(xv[i]))).abs());
            mc = max(mc, (f64::from(vc[i]) - reference::cos(f64::from(xv[i]))).abs());
        }
        x += 1.0e-3;
    }
    assert!(ms < 1.0e-7);
    assert!(mc < 1.0e-7);
}

// CPP: Vec4Tests::TestVec4Tan
#[test]
fn test_vec4_tan() {
    // Check edge cases
    assert_eq!(Vec4::replicate(0.0).tan(), Vec4::zero());
    assert!(Vec4::replicate(0.5 * JPH_PI - 1.0e-6).tan().get_x() > 1.0e6);
    assert!(Vec4::replicate(0.5 * JPH_PI + 1.0e-6).tan().get_x() < -1.0e6);

    let mut max_error = 0.0;
    let mut x: f32 = -100.0 * JPH_PI;
    while x < 100.0 * JPH_PI {
        // Create a vector with intermediate values
        let xv = Vec4::replicate(x) + STEPS;
        let v = xv.tan();
        for i in 0..4 {
            let expected = reference::tan(f64::from(xv[i]));
            // Take relative error
            max_error = max(max_error, (f64::from(v[i]) - expected).abs()) / max(1.0, expected.abs());
        }
        x += 1.0e-3;
    }
    assert!(max_error < 1.5e-7);
}

// CPP: Vec4Tests::TestVec4ASin
#[test]
fn test_vec4_asin() {
    // Check edge cases
    assert_eq!(Vec4::replicate(0.0).asin(), Vec4::zero());
    assert_eq!(Vec4::one().asin(), Vec4::replicate(0.5 * JPH_PI));
    assert_eq!(Vec4::replicate(-1.0).asin(), Vec4::replicate(-0.5 * JPH_PI));

    let mut max_error = 0.0;
    let mut x: f32 = -1.0;
    while x <= 1.0 {
        // Create a vector with intermediate values
        let xv = Vec4::min(Vec4::replicate(x) + STEPS, Vec4::one());
        let v = xv.asin();
        for i in 0..4 {
            let expected = reference::asin(f64::from(xv[i]));
            max_error = max(max_error, (f64::from(v[i]) - expected).abs());
        }
        x += 1.0e-3;
    }
    assert!(max_error < 2.0e-7);

    // Check that inputs are clamped as promised
    assert_eq!(Vec4::replicate(-1.1).asin(), Vec4::replicate(-0.5 * JPH_PI));
    assert_eq!(Vec4::replicate(1.1).asin(), Vec4::replicate(0.5 * JPH_PI));
}

// CPP: Vec4Tests::TestVec4ACos
#[test]
fn test_vec4_acos() {
    // Check edge cases
    assert_eq!(Vec4::replicate(0.0).acos(), Vec4::replicate(0.5 * JPH_PI));
    assert_eq!(Vec4::one().acos(), Vec4::zero());
    assert_eq!(Vec4::replicate(-1.0).acos(), Vec4::replicate(JPH_PI));

    let mut max_error = 0.0;
    let mut x: f32 = -1.0;
    while x <= 1.0 {
        // Create a vector with intermediate values
        let xv = Vec4::min(Vec4::replicate(x) + STEPS, Vec4::one());
        let v = xv.acos();
        for i in 0..4 {
            let expected = reference::acos(f64::from(xv[i]));
            max_error = max(max_error, (f64::from(v[i]) - expected).abs());
        }
        x += 1.0e-3;
    }
    assert!(max_error < 3.5e-7);

    // Check that inputs are clamped as promised
    assert_eq!(Vec4::replicate(-1.1).acos(), Vec4::replicate(JPH_PI));
    assert_eq!(Vec4::replicate(1.1).acos(), Vec4::zero());
}

// CPP: Vec4Tests::TestVec4ATan
#[test]
fn test_vec4_atan() {
    // Check edge cases
    assert_eq!(Vec4::replicate(0.0).atan(), Vec4::zero());
    assert_eq!(Vec4::replicate(f32::MAX).atan(), Vec4::replicate(0.5 * JPH_PI));
    assert_eq!(Vec4::replicate(-f32::MAX).atan(), Vec4::replicate(-0.5 * JPH_PI));

    let mut max_error = 0.0;
    let mut x: f32 = -100.0;
    while x < 100.0 {
        // Create a vector with intermediate values
        let xv = Vec4::replicate(x) + STEPS;
        let v = xv.atan();
        for i in 0..4 {
            let expected = reference::atan(f64::from(xv[i]));
            max_error = max(max_error, (f64::from(v[i]) - expected).abs());
        }
        x += 1.0e-3;
    }
    assert!(max_error < 1.5e-7);
}

// CPP: Vec4Tests::TestVec4ATan2
#[test]
fn test_vec4_atan2() {
    let r = Vec4::replicate;

    // Test the axis
    assert_eq!(Vec4::atan2(Vec4::zero(), r(10.0)), Vec4::zero());
    assert_eq!(Vec4::atan2(Vec4::zero(), r(-10.0)), r(JPH_PI));
    assert_eq!(Vec4::atan2(r(10.0), Vec4::zero()), r(0.5 * JPH_PI));
    assert_eq!(Vec4::atan2(r(-10.0), Vec4::zero()), r(-0.5 * JPH_PI));

    // Test the 4 quadrants
    assert_eq!(Vec4::atan2(r(10.0), r(10.0)), r(0.25 * JPH_PI));
    assert_eq!(Vec4::atan2(r(10.0), r(-10.0)), r(0.75 * JPH_PI));
    assert_eq!(Vec4::atan2(r(-10.0), r(-10.0)), r(-0.75 * JPH_PI));
    assert_eq!(Vec4::atan2(r(-10.0), r(10.0)), r(-0.25 * JPH_PI));

    // Intermediate values
    const STEPS: Vec4 = Vec4::new(0.0e-3, 2.5e-3, 5.0e-3, 7.5e-3);

    let mut max_error = 0.0;
    let mut y: f32 = -5.0;
    while y < 5.0 {
        let yv = r(y) + STEPS;
        let mut x: f32 = -5.0;
        while x < 5.0 {
            let xv = r(x) + STEPS;
            let v = Vec4::atan2(yv, xv);
            for i in 0..4 {
                let expected = reference::atan2(f64::from(yv[i]), f64::from(xv[i]));
                max_error = max(max_error, (f64::from(v[i]) - expected).abs());
            }
            x += 1.0e-2;
        }
        y += 1.0e-2;
    }
    assert!(max_error < 3.0e-7);
}

// CPP: Vec4Tests::TestVec4ConvertToString
#[test]
fn test_vec4_convert_to_string() {
    let v = Vec4::new(1.0, 2.0, 3.0, 4.0);
    assert_eq!(v.to_string(), "1, 2, 3, 4");
}

// CPP: Vec4Tests::TestVec4CompressUnitVector
#[test]
fn test_vec4_compress_unit_vector() {
    // We want these to be preserved exactly
    assert_eq!(
        Vec4::decompress_unit_vector(Vec4::new(1.0, 0.0, 0.0, 0.0).compress_unit_vector()),
        Vec4::new(1.0, 0.0, 0.0, 0.0)
    );
    assert_eq!(
        Vec4::decompress_unit_vector(Vec4::new(0.0, 1.0, 0.0, 0.0).compress_unit_vector()),
        Vec4::new(0.0, 1.0, 0.0, 0.0)
    );
    assert_eq!(
        Vec4::decompress_unit_vector(Vec4::new(0.0, 0.0, 1.0, 0.0).compress_unit_vector()),
        Vec4::new(0.0, 0.0, 1.0, 0.0)
    );
    assert_eq!(
        Vec4::decompress_unit_vector(Vec4::new(0.0, 0.0, 0.0, 1.0).compress_unit_vector()),
        Vec4::new(0.0, 0.0, 0.0, 1.0)
    );
    assert_eq!(
        Vec4::decompress_unit_vector(Vec4::new(-1.0, 0.0, 0.0, 0.0).compress_unit_vector()),
        Vec4::new(-1.0, 0.0, 0.0, 0.0)
    );
    assert_eq!(
        Vec4::decompress_unit_vector(Vec4::new(0.0, -1.0, 0.0, 0.0).compress_unit_vector()),
        Vec4::new(0.0, -1.0, 0.0, 0.0)
    );
    assert_eq!(
        Vec4::decompress_unit_vector(Vec4::new(0.0, 0.0, -1.0, 0.0).compress_unit_vector()),
        Vec4::new(0.0, 0.0, -1.0, 0.0)
    );
    assert_eq!(
        Vec4::decompress_unit_vector(Vec4::new(0.0, 0.0, 0.0, -1.0).compress_unit_vector()),
        Vec4::new(0.0, 0.0, 0.0, -1.0)
    );

    let mut random = Random::default();
    for _ in 0..1000 {
        let scale = |random: &mut Random| random.range(-1.0, 1.0);
        let v = Vec4::new(scale(&mut random), scale(&mut random), scale(&mut random), scale(&mut random)).normalized();
        let compressed = v.compress_unit_vector();
        let decompressed = Vec4::decompress_unit_vector(compressed);
        let diff: f32 = (decompressed - v).length();
        assert!(diff < 5.0e-3);
    }
}

// CPP: Vec4Tests::TestDifferenceOfProducts
#[test]
fn test_difference_of_products() {
    let a = Vec4::new(33962.035, 33962.0351, 33962.0352, 33962.0353);
    let b = Vec4::new(-30438.8, -30438.801, -30438.802, -30438.803);
    let c = Vec4::new(41563.4, 41563.401, 41563.402, 41563.403);
    let d = Vec4::new(-24871.969, -24871.970, -24871.971, -24871.972);
    let result = Vec4::difference_of_products(a, b, c, d);
    let expected: [f64; 4] =
        std::array::from_fn(|i| f64::from(a[i]) * f64::from(b[i]) - f64::from(c[i]) * f64::from(d[i]));
    assert_eq!(expected, [-75.165603637695312, 103.16904449462891, 36.836944580078125, 118.01546478271484]);
    // The products are in the order of 10^9, so the subtraction loses a lot of precision without fused multiply-add
    assert_eq!(result, Vec4::new(-128.0, 64.0, 0.0, 64.0));
}
