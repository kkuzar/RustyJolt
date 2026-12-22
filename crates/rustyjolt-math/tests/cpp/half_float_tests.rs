// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::half_float_conversion::*;
use rustyjolt_math::*;

// CPP: HalfFloatTests::TestHalfFloatToFloat
#[test]
fn test_half_float_to_float() {
    // Check all half float values, 4 at a time, skip NaN's and INF
    for v in (0..0x7c00_u32).step_by(2) {
        // Test value, next value and negative variants of both
        let half_float = UVec4::new(v | ((v + 1) << 16), (v | 0x8000) | (((v + 1) | 0x8000) << 16), 0, 0);

        // Compare the F16C version with the fallback version
        let flt1 = to_float(half_float).reinterpret_as_int();
        let flt2 = to_float_fallback(half_float).reinterpret_as_int();
        assert_eq!(flt1, flt2);
    }
}

/// Compares the F16C version with the fallback version.
fn check_float_to_half_float(value: u32, sign: u32) {
    let fvalue = f32::from_bits(value.wrapping_add(sign.wrapping_mul(0x8000_0000)));

    for mode in [RoundingMode::ToNearest, RoundingMode::ToPosInf, RoundingMode::ToNegInf] {
        assert_eq!(from_float(fvalue, mode), from_float_fallback(fvalue, mode), "{value:#x} {sign} {mode:?}");
    }
}

// CPP: HalfFloatTests::TestFloatToHalfFloat
#[test]
fn test_float_to_half_float() {
    for sign in 0..2 {
        // Zero and smallest possible float
        for value in 0..2 {
            check_float_to_half_float(value, sign);
        }

        // Floats that are large enough to become a denormalized half float, incrementing by smallest increment that can make a difference
        let first =
            ((FLOAT_EXPONENT_BIAS - HALF_FLT_EXPONENT_BIAS - HALF_FLT_MANTISSA_BITS) << FLOAT_EXPONENT_POS) as u32;
        let end = (FLOAT_EXPONENT_MASK << FLOAT_EXPONENT_POS) as u32;
        let step = 1 << (FLOAT_MANTISSA_BITS - HALF_FLT_MANTISSA_BITS - 2);
        for value in (first..end).step_by(step) {
            check_float_to_half_float(value, sign);
        }

        // INF
        check_float_to_half_float(0x7f800000, sign);

        // Nan
        check_float_to_half_float(0x7fc00000, sign);
    }
}

// CPP: HalfFloatTests::TestHalfFloatINF
#[test]
fn test_half_float_inf() {
    // Float -> half float
    assert_eq!(from_float_fallback(f32::from_bits(0x7f800000), RoundingMode::ToNearest), HALF_FLT_INF);
    assert_eq!(from_float_fallback(f32::from_bits(0xff800000), RoundingMode::ToNearest), HALF_FLT_INF_NEGATIVE);

    // Half float -> float
    let half_float = UVec4::new(u32::from(HALF_FLT_INF) | (u32::from(HALF_FLT_INF_NEGATIVE) << 16), 0, 0, 0);
    let flt = to_float_fallback(half_float).reinterpret_as_int();
    assert_eq!(flt, UVec4::new(0x7f800000, 0xff800000, 0, 0));
}

// CPP: HalfFloatTests::TestHalfFloatNaN
#[test]
fn test_half_float_nan() {
    // Float -> half float
    assert_eq!(from_float_fallback(f32::from_bits(0x7fc00000), RoundingMode::ToNearest), HALF_FLT_NANQ);
    assert_eq!(from_float_fallback(f32::from_bits(0xffc00000), RoundingMode::ToNearest), HALF_FLT_NANQ_NEGATIVE);

    // Half float -> float
    let half_float = UVec4::new(u32::from(HALF_FLT_NANQ) | (u32::from(HALF_FLT_NANQ_NEGATIVE) << 16), 0, 0, 0);
    let flt = to_float_fallback(half_float).reinterpret_as_int();
    assert_eq!(flt, UVec4::new(0x7fc00000, 0xffc00000, 0, 0));
}

/// Not in C++: each of the 65536 half floats converts back to itself in every mode, and the floats next to it and
/// in the middle to the next one round as IEEE 754 says. F16C keeps the payload of a NaN and makes it quiet.
#[test]
fn all_half_floats_round_trip_and_round_correctly() {
    use RoundingMode::{ToNearest, ToNegInf, ToPosInf};
    let float = |h: u16| to_float(UVec4::new(u32::from(h), 0, 0, 0)).get_x();
    for h in 0..=u16::MAX {
        let f = float(h);
        let quiet = if f.is_nan() { h | 0x200 } else { h };
        for mode in [ToNearest, ToPosInf, ToNegInf] {
            assert_eq!(from_float(f, mode), quiet, "{h:#x}");
        }

        if h & 0x7fff < 0x7c00 {
            // The next half float away from zero; after the largest one comes 2^16, which is infinity
            let next = if h & 0x7fff == 0x7bff { 65536.0_f32.copysign(f) } else { float(h + 1) };
            let middle = (f + next) * 0.5;
            let (toward, away) = if h < 0x8000 { (ToNegInf, ToPosInf) } else { (ToPosInf, ToNegInf) };
            let just_above = f32::from_bits(f.to_bits() + 1);
            for v in [just_above, f32::from_bits(middle.to_bits() - 1), middle, f32::from_bits(middle.to_bits() + 1)] {
                assert_eq!((from_float(v, toward), from_float(v, away)), (h, h + 1), "{v}");
            }
            assert_eq!(from_float(f32::from_bits(middle.to_bits() - 1), ToNearest), h);
            assert_eq!(from_float(middle, ToNearest), h + (h & 1));
            assert_eq!(from_float(f32::from_bits(middle.to_bits() + 1), ToNearest), h + 1);
        }
    }

    // NaN payloads
    assert_eq!(from_float(f32::from_bits(0x7f800001), ToNearest), 0x7e00);
    assert_eq!(from_float(f32::from_bits(0xffd5_6000), ToNegInf), 0xfeab);
    assert_eq!(to_float(UVec4::new(0x7c01, 0, 0, 0)).reinterpret_as_int().get_x(), 0x7fc0_2000);
    assert_eq!(to_float_fallback(UVec4::new(0x7c01, 0, 0, 0)).reinterpret_as_int().get_x(), 0x7f80_2000);
}
