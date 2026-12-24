// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `HalfFloat.h`. The conversions give the results of the F16C instructions, which C++ uses on x86.

use crate::{UVec4, Vec4};

/// A 16 bit float.
pub type HalfFloat = u16;

/// The largest half float.
pub const HALF_FLT_MAX: HalfFloat = 0x7bff;
/// The smallest half float.
pub const HALF_FLT_MAX_NEGATIVE: HalfFloat = 0xfbff;
/// Infinity.
pub const HALF_FLT_INF: HalfFloat = 0x7c00;
/// Minus infinity.
pub const HALF_FLT_INF_NEGATIVE: HalfFloat = 0xfc00;
/// A quiet NaN.
pub const HALF_FLT_NANQ: HalfFloat = 0x7e00;
/// A quiet NaN with the sign bit.
pub const HALF_FLT_NANQ_NEGATIVE: HalfFloat = 0xfe00;

/// The namespace `HalfFloatConversion` of C++.
#[allow(missing_docs)] // The layout constants describe themselves
pub mod half_float_conversion {
    use super::*;

    pub const FLOAT_SIGN_POS: i32 = 31;
    pub const FLOAT_EXPONENT_POS: i32 = 23;
    pub const FLOAT_EXPONENT_BITS: i32 = 8;
    pub const FLOAT_EXPONENT_MASK: i32 = (1 << FLOAT_EXPONENT_BITS) - 1;
    pub const FLOAT_EXPONENT_BIAS: i32 = 127;
    pub const FLOAT_MANTISSA_BITS: i32 = 23;
    pub const FLOAT_MANTISSA_MASK: i32 = (1 << FLOAT_MANTISSA_BITS) - 1;
    pub const FLOAT_EXPONENT_AND_MANTISSA_MASK: i32 = FLOAT_MANTISSA_MASK + (FLOAT_EXPONENT_MASK << FLOAT_EXPONENT_POS);

    pub const HALF_FLT_SIGN_POS: i32 = 15;
    pub const HALF_FLT_EXPONENT_POS: i32 = 10;
    pub const HALF_FLT_EXPONENT_BITS: i32 = 5;
    pub const HALF_FLT_EXPONENT_MASK: i32 = (1 << HALF_FLT_EXPONENT_BITS) - 1;
    pub const HALF_FLT_EXPONENT_BIAS: i32 = 15;
    pub const HALF_FLT_MANTISSA_BITS: i32 = 10;
    pub const HALF_FLT_MANTISSA_MASK: i32 = (1 << HALF_FLT_MANTISSA_BITS) - 1;
    pub const HALF_FLT_EXPONENT_AND_MANTISSA_MASK: i32 =
        HALF_FLT_MANTISSA_MASK + (HALF_FLT_EXPONENT_MASK << HALF_FLT_EXPONENT_POS);

    /// How to round a float that no half float holds exactly. C++ calls it `ERoundingMode`.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum RoundingMode {
        ToNegInf,
        ToPosInf,
        ToNearest,
    }

    /// Converts a float to a half float, as the generic code of C++: every NaN becomes `HALF_FLT_NANQ` with the sign.
    #[inline]
    pub fn from_float_fallback(v: f32, mode: RoundingMode) -> HalfFloat {
        let value = v.to_bits();
        let exponent = (value >> FLOAT_EXPONENT_POS) as i32 & FLOAT_EXPONENT_MASK;
        let mut mantissa = value & FLOAT_MANTISSA_MASK as u32;
        let sign = (value >> (FLOAT_SIGN_POS - HALF_FLT_SIGN_POS)) as u16 & (1 << HALF_FLT_SIGN_POS);
        // True when a directed mode rounds away from zero
        let away = mode != RoundingMode::ToNearest && (sign == 0) == (mode == RoundingMode::ToPosInf);

        // NaN or INF
        if exponent == FLOAT_EXPONENT_MASK {
            return sign | if mantissa == 0 { HALF_FLT_INF } else { HALF_FLT_NANQ };
        }

        // Rebias the exponent for half floats
        let rebiased = exponent - FLOAT_EXPONENT_BIAS + HALF_FLT_EXPONENT_BIAS;

        // Overflow to infinity
        if rebiased >= HALF_FLT_EXPONENT_MASK {
            let round_up = mode == RoundingMode::ToNearest || away;
            return sign | if round_up { HALF_FLT_INF } else { HALF_FLT_MAX };
        }

        // Underflow to zero
        if rebiased < -HALF_FLT_MANTISSA_BITS {
            return sign | u16::from(away && value & FLOAT_EXPONENT_AND_MANTISSA_MASK as u32 != 0);
        }

        let (hf_exponent, shift) = if rebiased <= 0 {
            // Denormalized half float: add the implicit 1 bit to the mantissa
            mantissa |= 1 << FLOAT_MANTISSA_BITS;
            (0, FLOAT_MANTISSA_BITS - HALF_FLT_MANTISSA_BITS + 1 - rebiased)
        } else {
            ((rebiased << HALF_FLT_EXPONENT_POS) as u16, FLOAT_MANTISSA_BITS - HALF_FLT_MANTISSA_BITS)
        };

        let hf_mantissa = (mantissa >> shift) as u16;
        let hf = sign | hf_exponent | hf_mantissa;

        // The bits that are discarded
        let remainder = mantissa & ((1 << shift) - 1);
        let round_up = if mode == RoundingMode::ToNearest {
            let threshold = 1 << (shift - 1);
            remainder > threshold || (remainder == threshold && hf_mantissa & 1 != 0)
        } else {
            away && remainder != 0
        };

        // May overflow to infinity
        hf + u16::from(round_up)
    }

    /// Converts a float to a half float. A NaN keeps the upper bits of its payload and becomes quiet.
    #[inline]
    pub fn from_float(v: f32, mode: RoundingMode) -> HalfFloat {
        let half = from_float_fallback(v, mode);
        if v.is_nan() {
            half | ((v.to_bits() >> (FLOAT_MANTISSA_BITS - HALF_FLT_MANTISSA_BITS)) as u16 & 0x3ff)
        } else {
            half
        }
    }

    /// Converts the 4 half floats in the lower 64 bits, as the generic code of C++: a NaN stays signalling.
    #[inline]
    pub fn to_float_fallback(v: UVec4) -> Vec4 {
        const SHIFT: u32 = (FLOAT_EXPONENT_POS - HALF_FLT_EXPONENT_POS) as u32;
        const SIGN_SHIFT: u32 = (FLOAT_SIGN_POS - HALF_FLT_SIGN_POS) as u32;
        let replicate = |v: i32| UVec4::replicate(v as u32);

        let value = v.expand4_uint16_lo();

        // Normal half float: shift the exponent and mantissa into place and update the exponent bias
        let exponent_mantissa = UVec4::and(value, replicate(HALF_FLT_EXPONENT_AND_MANTISSA_MASK))
            .logical_shift_left::<SHIFT>()
            + replicate((FLOAT_EXPONENT_BIAS - HALF_FLT_EXPONENT_BIAS) << FLOAT_EXPONENT_POS);

        // Denormalized half float: renormalize the float
        let magic = replicate((FLOAT_EXPONENT_BIAS - HALF_FLT_EXPONENT_BIAS + 1) << FLOAT_EXPONENT_POS);
        let denormalized = ((exponent_mantissa + replicate(1 << FLOAT_EXPONENT_POS)).reinterpret_as_float()
            - magic.reinterpret_as_float())
        .reinterpret_as_int();

        // NaN or INF: set all exponent bits
        let nan_inf = UVec4::or(exponent_mantissa, replicate(FLOAT_EXPONENT_MASK << FLOAT_EXPONENT_POS));

        let exponent_mask = replicate(HALF_FLT_EXPONENT_MASK << HALF_FLT_EXPONENT_POS);
        let exponent = UVec4::and(value, exponent_mask);
        let is_denormalized = UVec4::equals(exponent, UVec4::zero());
        let is_nan_inf = UVec4::equals(exponent, exponent_mask);
        let result =
            UVec4::select(UVec4::select(exponent_mantissa, nan_inf, is_nan_inf), denormalized, is_denormalized);

        let sign = UVec4::and(value, replicate(1 << HALF_FLT_SIGN_POS)).logical_shift_left::<SIGN_SHIFT>();
        UVec4::or(sign, result).reinterpret_as_float()
    }

    /// Converts the 4 half floats in the lower 64 bits. A NaN becomes quiet.
    #[inline]
    pub fn to_float(v: UVec4) -> Vec4 {
        let r = to_float_fallback(v).reinterpret_as_int();
        // Above the bits of infinity without the sign: a NaN
        let quiet = |x: u32| if x & 0x7fff_ffff > 0x7f80_0000 { x | 0x0040_0000 } else { x };
        UVec4::load_int4(&r.store_int4().map(quiet)).reinterpret_as_float()
    }
}

/// Run by `cargo kani -p rustyjolt-math`.
#[cfg(kani)]
mod proofs {
    use super::half_float_conversion::{RoundingMode::*, from_float, to_float};
    use super::*;

    /// A half float in any lane comes back in each rounding mode. A NaN comes back quiet.
    #[kani::proof]
    fn half_float_round_trip() {
        let (halves, lane): ([HalfFloat; 4], usize) = (kani::any(), kani::any());
        kani::assume(lane < 4);
        let [a, b, c, d] = halves.map(u32::from);
        let float = to_float(UVec4::new(a | b << 16, c | d << 16, 0, 0))[lane];
        let is_nan = halves[lane] & 0x7fff > HALF_FLT_INF;
        assert!(float.is_nan() == is_nan);
        for mode in [ToNegInf, ToPosInf, ToNearest] {
            assert!(from_float(float, mode) == halves[lane] | if is_nan { 0x200 } else { 0 });
        }
        kani::cover!(halves[lane] == 0x8001, "the smallest denormal, negative");
        kani::cover!(is_nan && halves[lane] & 0x200 == 0, "a signalling NaN");
    }

    /// The directed modes give the two half floats next to a float, and the nearest is one of them.
    #[kani::proof]
    fn half_float_rounding() {
        let v: f32 = kani::any();
        kani::assume(!v.is_nan());
        let [low, high, near] = [ToNegInf, ToPosInf, ToNearest].map(|mode| from_float(v, mode));
        let float = |half: HalfFloat| to_float(UVec4::new(half.into(), 0, 0, 0)).get_x();
        assert!(float(low) <= v && v <= float(high));
        assert!(low.abs_diff(high) <= 1 && (near == low || near == high));
        kani::cover!((low, near) == (HALF_FLT_MAX, HALF_FLT_INF));
        kani::cover!(low == HALF_FLT_MAX && near == HALF_FLT_MAX && v > 65504.0);
        kani::cover!(low == 0x8001 && high == 0x8000, "between the smallest denormal and zero");
    }
}
