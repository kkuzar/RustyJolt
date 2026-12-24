// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The oracle runs on ARM, where some functions give other bits than with SSE4.1. For those inputs the golden files
//! have no records, so these tests hold the results of the SSE4.1 instructions.

use rustyjolt_math::*;

const NAN: f32 = f32::NAN;

fn bits(v: Vec4) -> [u32; 4] {
    v.reinterpret_as_int().store_int4()
}

#[test]
fn min_max_return_the_second_operand() {
    // minps and maxps: when both are zero or one is NaN, the result is the second operand. NEON orders -0 before 0
    // and returns NaN.
    let (a, b) = (Vec4::new(0.0, -0.0, NAN, 1.0), Vec4::new(-0.0, 0.0, 1.0, NAN));
    assert_eq!(bits(Vec4::min(a, b)), bits(b));
    assert_eq!(bits(Vec4::max(a, b)), bits(b));
    let (a, b) = (Vec3::new(0.0, -0.0, NAN), Vec3::new(-0.0, 0.0, 1.0));
    assert_eq!(bits(Vec3::min(a, b).into()), bits(b.into()));
    assert_eq!(bits(Vec3::max(a, b).into()), bits(b.into()));
    let (a, b) = (DVec3::new(0.0, -0.0, f64::NAN), DVec3::new(-0.0, 0.0, 1.0));
    for v in [DVec3::min(a, b), DVec3::max(a, b)] {
        assert_eq!([0, 1, 2].map(|i| v[i].to_bits()), [0, 1, 2].map(|i| b[i].to_bits()));
    }
    assert_eq!(Vec4::new(0.0, -0.0, 1.0, 1.0).reduce_min().to_bits(), (-0.0_f32).to_bits());
    assert_eq!(Vec3::new(-0.0, 0.0, -1.0).reduce_max().to_bits(), 0);
}

#[test]
fn abs_keeps_negative_zero() {
    // max(0 - x, x) with 0 - -0 = 0: both are zero, so the result is x. NEON (and AVX512) give 0.
    let v = Vec4::new(-0.0, 0.0, -1.0, 1.0);
    assert_eq!(bits(v.abs()), bits(Vec4::new(-0.0, 0.0, 1.0, 1.0)));
    assert_eq!(bits(Vec3::replicate(-0.0).abs().into()), [0x8000_0000; 4]);
    assert_eq!(DVec3::replicate(-0.0).abs()[0].to_bits(), 1 << 63);
}

#[test]
fn conversions_are_signed() {
    // cvttps2dq: 0x80000000 when the value does not fit in an int. NEON converts to unsigned and saturates.
    let i = Vec4::new(-1.9, 2147483648.0, -2147483648.0, NAN).to_int();
    assert_eq!(i, UVec4::new(!0, 0x8000_0000, 0x8000_0000, 0x8000_0000));
    let i = Vec4::new(3.0e9, -3.0e9, f32::INFINITY, 2147483520.0).to_int();
    assert_eq!(i, UVec4::new(0x8000_0000, 0x8000_0000, 0x8000_0000, 0x7fff_ff80));

    // cvtdq2ps
    let f = UVec4::new(!0, 0x8000_0000, 0x7fff_ffff, 5).to_float();
    assert_eq!(f, Vec4::new(-1.0, -2147483648.0, 2147483648.0, 5.0));
}

#[test]
fn cross_product_of_zero_is_positive_zero() {
    // 0 - v. NEON negates, which gives -0.
    let m = Mat44::cross_product(Vec3::zero());
    assert!((0..3).all(|c| bits(m.get_column4(c)) == [0; 4]));
}

#[test]
fn min_max_with_a_constant_zero() {
    // The compiler sees the constant and not the variable: see `sse_min` for the wrong code this gave on arm64.
    #[inline(never)]
    fn min_max(v: Vec4) -> [Vec4; 8] {
        let (zero, negative) = (Vec4::zero(), Vec4::replicate(-0.0));
        [
            Vec4::min(v, zero),
            Vec4::min(v, negative),
            Vec4::max(v, zero),
            Vec4::max(v, negative),
            Vec4::min(zero, v),
            Vec4::min(negative, v),
            Vec4::max(zero, v),
            Vec4::max(negative, v),
        ]
    }
    #[inline(never)]
    fn scalar_min_max(v: f64) -> [f64; 4] {
        [sse_min(v, 0.0), sse_max(v, -0.0), std_min(0.0, v), std_max(-0.0, v)]
    }
    for v in [0.0, -0.0] {
        let (z, n, v4) = ([0; 4], [0x8000_0000; 4], Vec4::replicate(v));
        assert_eq!(min_max(v4).map(bits), [z, n, z, n, bits(v4), bits(v4), bits(v4), bits(v4)]);
        let expected = [0.0_f64, -0.0, 0.0, -0.0].map(f64::to_bits);
        assert_eq!(scalar_min_max(f64::from(v)).map(f64::to_bits), expected);
    }
}

#[test]
fn sin_cos_of_a_huge_angle() {
    // The quadrant 0.6366 * 1e10 + 0.5 does not fit in an int. cvttps2dq gives 0x80000000 and cvtdq2ps -2147483648. The
    // result has no use, but it must be the same on all CPUs. The values come from a separate calculation in Python.
    let (sin, cos) = Vec4::replicate(1.0e10).sin_cos();
    assert_eq!((bits(sin), bits(cos)), ([0xff800000; 4], [0x7f800000; 4]));
}

#[test]
fn nan_has_a_component_index() {
    // C++ reads component 32 of the vector when no component is equal to the highest one
    let v = Vec4::replicate(NAN);
    assert!(v.get_highest_component_index() < 4 && v.get_lowest_component_index() < 4);
    Quat::from(v).compress_unit_quat();
}

/// Each value of a component with the other ones at 0. Kani proves the rest, but not with a square root.
#[test]
fn compressed_components_come_back() {
    let mut num_compared = 0;
    for highest in (0..8).map(|i| (i & 3) << 29 | i >> 2 << 31) {
        for shift in [0, 14] {
            for value in (0..=0x3ffe).map(|n| highest | 0x1fff << (14 - shift) | n << shift) {
                let v = Vec3::decompress_unit_vector(value);
                if highest >> 29 & 3 < 3 && n_is_not_highest(value >> shift & 0x3fff, 0x3ffe) {
                    assert_eq!(v.compress_unit_vector(), value);
                    num_compared += 1;
                }
            }
        }
        for shift in [0, 9, 18] {
            for value in (0..=0x1fe).map(|n| highest | (0xff << 18 | 0xff << 9 | 0xff) & !(0x1ff << shift) | n << shift)
            {
                if n_is_not_highest(value >> shift & 0x1ff, 0x1fe) {
                    assert_eq!(Quat::decompress_unit_quat(value).compress_unit_quat(), value);
                    num_compared += 1;
                }
            }
        }
    }
    assert_eq!(num_compared, 6 * 2 * (0x3fff - 2) + 8 * 3 * (0x1ff - 2));
}

/// At both ends of the range a component is as high as the stored highest one.
fn n_is_not_highest(n: u32, max: u32) -> bool {
    n != 0 && n != max
}
