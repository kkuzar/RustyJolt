// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Operations on four lanes with the crate `wide`, for the few places where the compiler does not find the vector
//! instructions itself. They give the same bits as the functions of [`Vec4`] and [`UVec4`], which are as fast in all other
//! places.

use crate::{UVec4, Vec4};
use wide::{f32x4, u32x4};

/// [`Vec4::min`]
#[inline(always)]
pub fn min(a: Vec4, b: Vec4) -> Vec4 {
    let (a, b) = (f32x4::from_array(a.0), f32x4::from_array(b.0));
    Vec4(a.simd_lt(b).bitselect(a, b).to_array())
}

/// [`Vec4::max`]
#[inline(always)]
pub fn max(a: Vec4, b: Vec4) -> Vec4 {
    let (a, b) = (f32x4::from_array(a.0), f32x4::from_array(b.0));
    Vec4(a.simd_gt(b).bitselect(a, b).to_array())
}

/// [`Vec4::less`]
#[inline(always)]
pub fn less(a: Vec4, b: Vec4) -> UVec4 {
    UVec4(f32x4::from_array(a.0).simd_lt(f32x4::from_array(b.0)).to_bits().to_array())
}

/// [`Vec4::greater`]
#[inline(always)]
pub fn greater(a: Vec4, b: Vec4) -> UVec4 {
    less(b, a)
}

/// [`UVec4::or`]
#[inline(always)]
pub fn or(a: UVec4, b: UVec4) -> UVec4 {
    UVec4((u32x4::from_array(a.0) | u32x4::from_array(b.0)).to_array())
}

/// [`UVec4::to_float`]
#[inline(always)]
pub fn to_float(v: UVec4) -> Vec4 {
    Vec4(f32x4::from_i32x4(u32x4::from_array(v.0).cast_signed()).to_array())
}

/// [`UVec4::get_trues`]
#[inline(always)]
pub fn get_trues(v: UVec4) -> u32 {
    f32x4::from_bits(u32x4::from_array(v.0)).to_bitmask()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// All pairs of special values, then random bits.
    #[test]
    fn equal_to_the_scalar_definitions() {
        let special = [
            0,
            1,
            0x7f_ffff,
            0x80_0000,
            0x3f80_0000,
            0x4b80_0001,
            0x7f7f_ffff,
            0x7f80_0000,
            0x7f80_0001,
            0x7fc0_0000,
            0x7fff_ffff,
        ];
        let special: Vec<u32> = special.into_iter().flat_map(|v| [v, v | 1 << 31]).collect();
        let pairs = special.iter().flat_map(|&a| special.iter().map(move |&b| (a, b)));
        let mut state = 1_u64;
        let mut random = || {
            state = state.wrapping_mul(0x5851_f42d_4c95_7f2d).wrapping_add(1);
            (state >> 32) as u32
        };
        let random = std::iter::repeat_with(|| (random(), random())).take(100_000);
        let pairs: Vec<(u32, u32)> = pairs.chain(random).collect();
        for lanes in pairs.windows(4) {
            let (a, b): ([_; 4], [_; 4]) = (std::array::from_fn(|i| lanes[i].0), std::array::from_fn(|i| lanes[i].1));
            let floats = |f: fn(Vec4, Vec4) -> Vec4| f(Vec4(a.map(f32::from_bits)), Vec4(b.map(f32::from_bits)));
            let masks = |f: fn(Vec4, Vec4) -> UVec4| f(Vec4(a.map(f32::from_bits)), Vec4(b.map(f32::from_bits))).0;
            let scalar = |f: fn(f32, f32) -> u32| -> [u32; 4] {
                std::array::from_fn(|i| f(f32::from_bits(a[i]), f32::from_bits(b[i])))
            };
            let mask = |v: bool| if v { u32::MAX } else { 0 };
            assert_eq!(
                floats(min).0.map(f32::to_bits),
                std::array::from_fn(|i| if masks(less)[i] != 0 { a[i] } else { b[i] })
            );
            assert_eq!(
                floats(max).0.map(f32::to_bits),
                std::array::from_fn(|i| if masks(greater)[i] != 0 { a[i] } else { b[i] })
            );
            assert_eq!(masks(less), scalar(|a, b| u32::from(a < b)).map(|v| mask(v != 0)));
            assert_eq!(masks(greater), scalar(|a, b| u32::from(a > b)).map(|v| mask(v != 0)));
            assert_eq!(or(UVec4(a), UVec4(b)).0, std::array::from_fn(|i| a[i] | b[i]));
            assert_eq!(to_float(UVec4(a)).0.map(f32::to_bits), a.map(|v| (v as i32 as f32).to_bits()));
            assert_eq!(get_trues(UVec4(a)), (0..4).map(|i| a[i] >> 31 << i).sum());
        }
    }
}
