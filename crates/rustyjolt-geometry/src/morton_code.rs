// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::AABox;
use rustyjolt_math::Vec3;

/// Calculates Morton codes.
pub struct MortonCode;

impl MortonCode {
    /// Converts a number from 0 to 1 to 10 bits, with 2 zeros before each bit. NaN gives 0.
    pub fn expand_bits(v: f32) -> u32 {
        debug_assert!(v.is_nan() || (0.0..=1.0).contains(&v));
        let v = (v * 1023.0 + 0.5) as u32;
        let v = v.wrapping_mul(0x0001_0001) & 0xff00_00ff;
        let v = v.wrapping_mul(0x0000_0101) & 0x0f00_f00f;
        let v = v.wrapping_mul(0x0000_0011) & 0xc30c_30c3;
        v.wrapping_mul(0x0000_0005) & 0x4924_9249
    }

    /// The Morton code of a vector in `vector_bounds`. The code of an axis is 0 when the bounds are flat there;
    /// C++ then converts NaN to an integer, which is undefined.
    pub fn get_morton_code(vector: Vec3, vector_bounds: &AABox) -> u32 {
        let scaled = (vector - vector_bounds.min) / vector_bounds.get_size();
        let [x, y, z] = [0, 1, 2].map(|i| Self::expand_bits(scaled[i]));
        (x << 2) + (y << 1) + z
    }
}

/// Run by `cargo kani -Z stubbing -p rustyjolt-geometry`.
#[cfg(kani)]
mod proofs {
    use super::*;

    /// Bit `i` of the number goes to bit `3 * i`, and there are no other bits.
    #[kani::proof]
    fn morton_expand_bits() {
        let v: f32 = kani::any();
        kani::assume(v.is_nan() || (0.0..=1.0).contains(&v));
        let number = (v * 1023.0 + 0.5) as u32;
        let code = MortonCode::expand_bits(v);
        assert!(code & !0x0924_9249 == 0 && (0..10).all(|i| code >> (3 * i) & 1 == number >> i & 1));
        kani::cover!(code == 0x0924_9249);
        kani::cover!(v.is_nan());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flat_bounds() {
        let b = AABox::new(Vec3::new(0.0, 2.0, 0.0), Vec3::new(1.0, 2.0, 1.0));
        assert_eq!(MortonCode::get_morton_code(b.max, &b), 0b101 * 0x0924_9249);
        assert_eq!(MortonCode::get_morton_code(b.min, &b), 0);
    }
}
