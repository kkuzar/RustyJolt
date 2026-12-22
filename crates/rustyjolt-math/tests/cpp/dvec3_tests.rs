// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::*;
use std::hint::black_box;

/// The first float above 2.
const JUST_ABOVE_2: f32 = f32::from_bits(0x4000_0001);

// CPP: DVec3Tests::TestDVec3Zero
#[test]
fn test_dvec3_zero() {
    let v = DVec3::zero();

    assert_eq!(v.get_x(), 0.0);
    assert_eq!(v.get_y(), 0.0);
    assert_eq!(v.get_z(), 0.0);
}

// CPP: DVec3Tests::TestDVec3Axis
#[test]
fn test_dvec3_axis() {
    assert_eq!(DVec3::axis_x(), DVec3::new(1.0, 0.0, 0.0));
    assert_eq!(DVec3::axis_y(), DVec3::new(0.0, 1.0, 0.0));
    assert_eq!(DVec3::axis_z(), DVec3::new(0.0, 0.0, 1.0));
}

// CPP: DVec3Tests::TestVec3NaN
#[test]
fn test_vec3_nan() {
    let mut v = DVec3::nan();

    assert!(v.get_x().is_nan());
    assert!(v.get_y().is_nan());
    assert!(v.get_z().is_nan());
    assert!(v.is_nan());

    v.set_component(0, 0.0);
    assert!(v.is_nan());
    v.set_component(1, 0.0);
    assert!(v.is_nan());
    v.set_component(2, 0.0);
    assert!(!v.is_nan());
}

// CPP: DVec3Tests::TestDVec3ConstructComponents
#[test]
fn test_dvec3_construct_components() {
    let mut v = DVec3::new(1.0, 2.0, 3.0);

    // Test component access
    assert_eq!(v.get_x(), 1.0);
    assert_eq!(v.get_y(), 2.0);
    assert_eq!(v.get_z(), 3.0);

    // Test component access by [] operators
    assert_eq!(v[0], 1.0);
    assert_eq!(v[1], 2.0);
    assert_eq!(v[2], 3.0);

    // Test == and != operators
    assert_eq!(v, DVec3::new(1.0, 2.0, 3.0));
    assert_ne!(v, DVec3::new(1.0, 2.0, 4.0));

    // Set the components
    v.set_component(0, 4.0);
    v.set_component(1, 5.0);
    v.set_component(2, 6.0);
    assert_eq!(v, DVec3::new(4.0, 5.0, 6.0));

    // Set the components again
    v.set_x(7.0);
    v.set_y(8.0);
    v.set_z(9.0);
    assert_eq!(v, DVec3::new(7.0, 8.0, 9.0));

    // Set all components
    v.set(10.0, 11.0, 12.0);
    assert_eq!(v, DVec3::new(10.0, 11.0, 12.0));
}

// CPP: DVec3Tests::TestVec4ToDVec3
#[test]
fn test_vec4_to_dvec3() {
    assert_eq!(DVec3::from(Vec4::new(1.0, 3.0, 5.0, 7.0)), DVec3::new(1.0, 3.0, 5.0));
}

// CPP: DVec3Tests::TestDVec3Replicate
#[test]
fn test_dvec3_replicate() {
    assert_eq!(DVec3::replicate(2.0), DVec3::new(2.0, 2.0, 2.0));
}

// CPP: DVec3Tests::TestDVec3ToVec3
#[test]
fn test_dvec3_to_vec3() {
    assert_eq!(Vec3::from(DVec3::new(1.0, 3.0, 5.0)), Vec3::new(1.0, 3.0, 5.0));

    // Check rounding up and down. This value just does not fit in a float: only the lowest bit of the mantissa is set.
    // C++ repeats this while denormals are flushed to zero, which Rust never does.
    let v = black_box(f64::from_bits(0x4000_0000_0000_0001));
    assert_eq!(DVec3::new(2.0, v, -v).to_vec3_round_up(), Vec3::new(2.0, JUST_ABOVE_2, -2.0));
    assert_eq!(DVec3::new(2.0, v, -v).to_vec3_round_down(), Vec3::new(2.0, 2.0, -JUST_ABOVE_2));
}

// CPP: DVec3Tests::TestVec3MinMax
#[test]
fn test_vec3_min_max() {
    let v1 = DVec3::new(1.0, 5.0, 3.0);
    let v2 = DVec3::new(4.0, 2.0, 6.0);

    assert_eq!(DVec3::min(v1, v2), DVec3::new(1.0, 2.0, 3.0));
    assert_eq!(DVec3::max(v1, v2), DVec3::new(4.0, 5.0, 6.0));
}

// CPP: DVec3Tests::TestDVec3Clamp
#[test]
fn test_dvec3_clamp() {
    let v1 = DVec3::new(1.0, 2.0, 3.0);
    let v2 = DVec3::new(4.0, 5.0, 6.0);
    let v = DVec3::new(-1.0, 3.0, 7.0);

    assert_eq!(DVec3::clamp(v, v1, v2), DVec3::new(1.0, 3.0, 6.0));
}

// CPP: DVec3Tests::TestDVec3Trues
#[test]
fn test_dvec3_trues() {
    assert_eq!(DVec3::new(DVec3::FALSE, DVec3::FALSE, DVec3::FALSE).get_trues(), 0b0000);
    assert_eq!(DVec3::new(DVec3::TRUE, DVec3::FALSE, DVec3::FALSE).get_trues(), 0b0001);
    assert_eq!(DVec3::new(DVec3::FALSE, DVec3::TRUE, DVec3::FALSE).get_trues(), 0b0010);
    assert_eq!(DVec3::new(DVec3::TRUE, DVec3::TRUE, DVec3::FALSE).get_trues(), 0b0011);
    assert_eq!(DVec3::new(DVec3::FALSE, DVec3::FALSE, DVec3::TRUE).get_trues(), 0b0100);
    assert_eq!(DVec3::new(DVec3::TRUE, DVec3::FALSE, DVec3::TRUE).get_trues(), 0b0101);
    assert_eq!(DVec3::new(DVec3::FALSE, DVec3::TRUE, DVec3::TRUE).get_trues(), 0b0110);
    assert_eq!(DVec3::new(DVec3::TRUE, DVec3::TRUE, DVec3::TRUE).get_trues(), 0b0111);

    assert!(!DVec3::new(DVec3::FALSE, DVec3::FALSE, DVec3::FALSE).test_any_true());
    assert!(DVec3::new(DVec3::TRUE, DVec3::FALSE, DVec3::FALSE).test_any_true());
    assert!(DVec3::new(DVec3::FALSE, DVec3::TRUE, DVec3::FALSE).test_any_true());
    assert!(DVec3::new(DVec3::TRUE, DVec3::TRUE, DVec3::FALSE).test_any_true());
    assert!(DVec3::new(DVec3::FALSE, DVec3::FALSE, DVec3::TRUE).test_any_true());
    assert!(DVec3::new(DVec3::TRUE, DVec3::FALSE, DVec3::TRUE).test_any_true());
    assert!(DVec3::new(DVec3::FALSE, DVec3::TRUE, DVec3::TRUE).test_any_true());
    assert!(DVec3::new(DVec3::TRUE, DVec3::TRUE, DVec3::TRUE).test_any_true());

    assert!(!DVec3::new(DVec3::FALSE, DVec3::FALSE, DVec3::FALSE).test_all_true());
    assert!(!DVec3::new(DVec3::TRUE, DVec3::FALSE, DVec3::FALSE).test_all_true());
    assert!(!DVec3::new(DVec3::FALSE, DVec3::TRUE, DVec3::FALSE).test_all_true());
    assert!(!DVec3::new(DVec3::TRUE, DVec3::TRUE, DVec3::FALSE).test_all_true());
    assert!(!DVec3::new(DVec3::FALSE, DVec3::FALSE, DVec3::TRUE).test_all_true());
    assert!(!DVec3::new(DVec3::TRUE, DVec3::FALSE, DVec3::TRUE).test_all_true());
    assert!(!DVec3::new(DVec3::FALSE, DVec3::TRUE, DVec3::TRUE).test_all_true());
    assert!(DVec3::new(DVec3::TRUE, DVec3::TRUE, DVec3::TRUE).test_all_true());
}

// CPP: DVec3Tests::TestDVec3Comparisons
#[test]
fn test_dvec3_comparisons() {
    // Can't directly check if equal to (true, false, true) because true = -NaN and -NaN != -NaN
    assert_eq!(DVec3::equals(DVec3::new(1.0, 2.0, 3.0), DVec3::new(1.0, 4.0, 3.0)).get_trues(), 0b101);
    assert_eq!(DVec3::less(DVec3::new(1.0, 2.0, 4.0), DVec3::new(1.0, 4.0, 3.0)).get_trues(), 0b010);
    assert_eq!(DVec3::less_or_equal(DVec3::new(1.0, 2.0, 4.0), DVec3::new(1.0, 4.0, 3.0)).get_trues(), 0b011);
    assert_eq!(DVec3::greater(DVec3::new(1.0, 2.0, 4.0), DVec3::new(1.0, 4.0, 3.0)).get_trues(), 0b100);
    assert_eq!(DVec3::greater_or_equal(DVec3::new(1.0, 2.0, 4.0), DVec3::new(1.0, 4.0, 3.0)).get_trues(), 0b101);
}

// CPP: DVec3Tests::TestDVec3FMA
#[test]
fn test_dvec3_fma() {
    assert_eq!(
        DVec3::fused_multiply_add(DVec3::new(1.0, 2.0, 3.0), DVec3::new(4.0, 5.0, 6.0), DVec3::new(7.0, 8.0, 9.0)),
        DVec3::new(1.0 * 4.0 + 7.0, 2.0 * 5.0 + 8.0, 3.0 * 6.0 + 9.0)
    );
}

// CPP: DVec3Tests::TestDVec3Select
#[test]
fn test_dvec3_select() {
    let true2 = f64::from_bits(1_u64 << 63);
    let false2 = f64::from_bits(!0_u64 >> 1);

    assert_eq!(
        DVec3::select(
            DVec3::new(1.0, 2.0, 3.0),
            DVec3::new(4.0, 5.0, 6.0),
            DVec3::new(DVec3::TRUE, DVec3::FALSE, DVec3::TRUE)
        ),
        DVec3::new(4.0, 2.0, 6.0)
    );
    assert_eq!(
        DVec3::select(
            DVec3::new(1.0, 2.0, 3.0),
            DVec3::new(4.0, 5.0, 6.0),
            DVec3::new(DVec3::FALSE, DVec3::TRUE, DVec3::FALSE)
        ),
        DVec3::new(1.0, 5.0, 3.0)
    );
    assert_eq!(
        DVec3::select(DVec3::new(1.0, 2.0, 3.0), DVec3::new(4.0, 5.0, 6.0), DVec3::new(true2, false2, true2)),
        DVec3::new(4.0, 2.0, 6.0)
    );
    assert_eq!(
        DVec3::select(DVec3::new(1.0, 2.0, 3.0), DVec3::new(4.0, 5.0, 6.0), DVec3::new(false2, true2, false2)),
        DVec3::new(1.0, 5.0, 3.0)
    );
}

// CPP: DVec3Tests::TestDVec3BitOps
#[test]
fn test_dvec3_bit_ops() {
    // Test all bit permutations
    let v1 = DVec3::new(f64::from_bits(0b0011), f64::from_bits(0b00110), f64::from_bits(0b001100));
    let v2 = DVec3::new(f64::from_bits(0b0101), f64::from_bits(0b01010), f64::from_bits(0b010100));

    assert_eq!(
        DVec3::or(v1, v2),
        DVec3::new(f64::from_bits(0b0111), f64::from_bits(0b01110), f64::from_bits(0b011100))
    );
    assert_eq!(
        DVec3::xor(v1, v2),
        DVec3::new(f64::from_bits(0b0110), f64::from_bits(0b01100), f64::from_bits(0b011000))
    );
    assert_eq!(
        DVec3::and(v1, v2),
        DVec3::new(f64::from_bits(0b0001), f64::from_bits(0b00010), f64::from_bits(0b000100))
    );
}

// CPP: DVec3Tests::TestDVec3Close
#[test]
fn test_dvec3_close() {
    assert!(DVec3::new(1.0, 2.0, 3.0).is_close(DVec3::new(1.001, 2.001, 3.001), 1.0e-4));
    assert!(!DVec3::new(1.0, 2.0, 3.0).is_close(DVec3::new(1.001, 2.001, 3.001), 1.0e-6));

    assert!(DVec3::new(1.001, 0.0, 0.0).is_normalized(1.0e-2));
    assert!(!DVec3::new(0.0, 1.001, 0.0).is_normalized(1.0e-4));

    assert!(DVec3::new(-1.0e-7, 1.0e-7, 1.0e-8).is_near_zero(1.0e-12));
    assert!(!DVec3::new(-1.0e-7, 1.0e-7, -1.0e-5).is_near_zero(1.0e-12));
}

// CPP: DVec3Tests::TestDVec3Operators
#[test]
fn test_dvec3_operators() {
    assert_eq!(-DVec3::new(1.0, 2.0, 3.0), DVec3::new(-1.0, -2.0, -3.0));

    let neg_zero = -DVec3::zero();
    assert_eq!(neg_zero, DVec3::zero());
    // When cross platform deterministic, we want to make sure that -0 is represented as 0
    assert_eq!(f64::to_bits(neg_zero.get_x()), 0);
    assert_eq!(f64::to_bits(neg_zero.get_y()), 0);
    assert_eq!(f64::to_bits(neg_zero.get_z()), 0);

    assert_eq!(DVec3::new(1.0, 2.0, 3.0) + Vec3::new(4.0, 5.0, 6.0), DVec3::new(5.0, 7.0, 9.0));
    assert_eq!(DVec3::new(1.0, 2.0, 3.0) - Vec3::new(6.0, 5.0, 4.0), DVec3::new(-5.0, -3.0, -1.0));

    assert_eq!(DVec3::new(1.0, 2.0, 3.0) + DVec3::new(4.0, 5.0, 6.0), DVec3::new(5.0, 7.0, 9.0));
    assert_eq!(DVec3::new(1.0, 2.0, 3.0) - DVec3::new(6.0, 5.0, 4.0), DVec3::new(-5.0, -3.0, -1.0));

    assert_eq!(DVec3::new(1.0, 2.0, 3.0) * DVec3::new(4.0, 5.0, 6.0), DVec3::new(4.0, 10.0, 18.0));
    assert_eq!(DVec3::new(1.0, 2.0, 3.0) * 2.0, DVec3::new(2.0, 4.0, 6.0));
    assert_eq!(4.0 * DVec3::new(1.0, 2.0, 3.0), DVec3::new(4.0, 8.0, 12.0));

    assert_eq!(DVec3::new(1.0, 2.0, 3.0) / 2.0, DVec3::new(0.5, 1.0, 1.5));
    assert_eq!(DVec3::new(1.0, 2.0, 3.0) / DVec3::new(2.0, 8.0, 24.0), DVec3::new(0.5, 0.25, 0.125));

    let mut v = DVec3::new(1.0, 2.0, 3.0);
    v *= DVec3::new(4.0, 5.0, 6.0);
    assert_eq!(v, DVec3::new(4.0, 10.0, 18.0));
    v *= 2.0;
    assert_eq!(v, DVec3::new(8.0, 20.0, 36.0));
    v /= 2.0;
    assert_eq!(v, DVec3::new(4.0, 10.0, 18.0));
    v += DVec3::new(1.0, 2.0, 3.0);
    assert_eq!(v, DVec3::new(5.0, 12.0, 21.0));
    v -= DVec3::new(1.0, 2.0, 3.0);
    assert_eq!(v, DVec3::new(4.0, 10.0, 18.0));
    v += Vec3::new(1.0, 2.0, 3.0);
    assert_eq!(v, DVec3::new(5.0, 12.0, 21.0));
    v -= Vec3::new(1.0, 2.0, 3.0);
    assert_eq!(v, DVec3::new(4.0, 10.0, 18.0));

    assert_eq!(DVec3::new(2.0, 4.0, 8.0).reciprocal(), DVec3::new(0.5, 0.25, 0.125));
}

// CPP: DVec3Tests::TestDVec3Abs
#[test]
fn test_dvec3_abs() {
    assert_eq!(DVec3::new(1.0, -2.0, 3.0).abs(), DVec3::new(1.0, 2.0, 3.0));
    assert_eq!(DVec3::new(-1.0, 2.0, -3.0).abs(), DVec3::new(1.0, 2.0, 3.0));
}

// CPP: DVec3Tests::TestDVec3Dot
#[test]
fn test_dvec3_dot() {
    assert_eq!(DVec3::new(2.0, 3.0, 4.0).dot(DVec3::new(5.0, 6.0, 7.0)), (2.0 * 5.0 + 3.0 * 6.0 + 4.0 * 7.0));
}

// CPP: DVec3Tests::TestDVec3Length
#[test]
fn test_dvec3_length() {
    assert_eq!(DVec3::new(2.0, 3.0, 4.0).length_sq(), (4.0 + 9.0 + 16.0));
    assert_eq!(DVec3::new(2.0, 3.0, 4.0).length(), (4.0 + 9.0 + 16.0_f64).sqrt());
}

// CPP: DVec3Tests::TestDVec3Sqrt
#[test]
fn test_dvec3_sqrt() {
    assert_eq!(DVec3::new(13.0, 15.0, 17.0).sqrt(), DVec3::new(13.0_f64.sqrt(), 15.0_f64.sqrt(), 17.0_f64.sqrt()));
}

// CPP: DVec3Tests::TestDVec3Equals
#[test]
fn test_dvec3_equals() {
    assert!(!(DVec3::new(13.0, 15.0, 17.0) == DVec3::new(13.0, 15.0, 19.0)));
    assert_eq!(DVec3::new(13.0, 15.0, 17.0), DVec3::new(13.0, 15.0, 17.0));
    assert_ne!(DVec3::new(13.0, 15.0, 17.0), DVec3::new(13.0, 15.0, 19.0));
}

// CPP: DVec3Tests::TestDVec3LoadStoreDouble3Unsafe
#[test]
fn test_dvec3_load_store_double3_unsafe() {
    let d3 = Double3::new(1.0, 2.0, 3.0);
    assert_eq!(DVec3::from(d3), DVec3::new(1.0, 2.0, 3.0));
    assert_eq!(DVec3::new(1.0, 2.0, 3.0).store_double3(), d3);
}

// CPP: DVec3Tests::TestDVec3StoreDouble3EdgeCases
#[test]
fn test_dvec3_store_double3_edge_cases() {
    // Negative, zero, and large values to stress SIMD lane handling
    {
        let v = DVec3::new(-1.23456789, 0.0, 1.23456789e10);
        let out = v.store_double3();
        assert_eq!(out.x, v.get_x());
        assert_eq!(out.y, v.get_y());
        assert_eq!(out.z, v.get_z());
    }

    // Negative zero can expose SIMD mask bugs
    {
        let v = DVec3::new(-0.0, -0.0, -0.0);
        let out = v.store_double3();
        assert_eq!(f64::to_bits(out.x), f64::to_bits(v.get_x()));
        assert_eq!(f64::to_bits(out.y), f64::to_bits(v.get_y()));
        assert_eq!(f64::to_bits(out.z), f64::to_bits(v.get_z()));
    }
}

// CPP: DVec3Tests::TestDVec3Cross
#[test]
fn test_dvec3_cross() {
    assert_eq!(DVec3::new(1.0, 0.0, 0.0).cross(DVec3::new(0.0, 1.0, 0.0)), DVec3::new(0.0, 0.0, 1.0));
    assert_eq!(DVec3::new(0.0, 1.0, 0.0).cross(DVec3::new(1.0, 0.0, 0.0)), DVec3::new(0.0, 0.0, -1.0));
    assert_eq!(DVec3::new(0.0, 1.0, 0.0).cross(DVec3::new(0.0, 0.0, 1.0)), DVec3::new(1.0, 0.0, 0.0));
    assert_eq!(DVec3::new(0.0, 0.0, 1.0).cross(DVec3::new(0.0, 1.0, 0.0)), DVec3::new(-1.0, 0.0, 0.0));
    assert_eq!(DVec3::new(0.0, 0.0, 1.0).cross(DVec3::new(1.0, 0.0, 0.0)), DVec3::new(0.0, 1.0, 0.0));
    assert_eq!(DVec3::new(1.0, 0.0, 0.0).cross(DVec3::new(0.0, 0.0, 1.0)), DVec3::new(0.0, -1.0, 0.0));
}

// CPP: DVec3Tests::TestDVec3Normalize
#[test]
fn test_dvec3_normalize() {
    assert_eq!(DVec3::new(3.0, 2.0, 1.0).normalized(), DVec3::new(3.0, 2.0, 1.0) / (9.0 + 4.0 + 1.0_f64).sqrt());
}

// CPP: DVec3Tests::TestDVec3Sign
#[test]
fn test_dvec3_sign() {
    assert_eq!(DVec3::new(1.2345, -6.7891, 0.0).get_sign(), DVec3::new(1.0, -1.0, 1.0));
    assert_eq!(DVec3::new(0.0, 2.3456, -7.8912).get_sign(), DVec3::new(1.0, 1.0, -1.0));
    // -0.0
    let neg_zero_u64 = black_box(0x8000000000000000_u64);
    let neg_zero = f64::from_bits(neg_zero_u64);
    assert_eq!(DVec3::new(neg_zero, 0.0, neg_zero).get_sign(), DVec3::new(-1.0, 1.0, -1.0));
    assert_eq!(DVec3::new(1.0, -1.0, 1.0).get_sign(), DVec3::new(1.0, -1.0, 1.0));
    // DBL_TRUE_MIN
    let denormal_u64 = black_box(0x0000000000000001_u64);
    let denormal = f64::from_bits(denormal_u64);
    assert_eq!(DVec3::new(denormal, -denormal, denormal).get_sign(), DVec3::new(1.0, -1.0, 1.0));
    assert_eq!(DVec3::new(f64::INFINITY, -f64::INFINITY, f64::INFINITY).get_sign(), DVec3::new(1.0, -1.0, 1.0));
}

// CPP: DVec3Tests::TestDVec3ConvertToString
#[test]
fn test_dvec3_convert_to_string() {
    let v = DVec3::new(1.0, 2.0, 3.0);
    assert_eq!(v.to_string(), "1, 2, 3");
}
