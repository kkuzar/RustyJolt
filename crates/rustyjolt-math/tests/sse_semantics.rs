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
