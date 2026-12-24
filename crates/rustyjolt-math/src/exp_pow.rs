// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `exp` and `pow` that give the same bits on every system. C++ uses the C library here, which differs between systems.
//! Both calculate in `f64` with `+ - * /` only, so that the `f64` result is far closer to the exact value than an `f32`
//! can show.

/// ln(2) in two parts, the first with zeros at the end, so that it times an exponent is exact.
const LN_2_HIGH: f64 = f64::from_bits(0x3fe6_2e42_fee0_0000);
const LN_2_LOW: f64 = f64::from_bits(0x3dea_39ef_3579_3c76);

/// e to the power `x`. Calculates in `f64` and rounds, so it differs by at most 1 ULP from the exact value.
pub fn exp(x: f32) -> f32 {
    if x.is_nan() { x } else { exp_f64(x.into()) }
}

/// `x` to the power `y`, with the special cases of C. Calculates in `f64` and rounds, so it differs by at most 1 ULP from
/// the exact value.
pub fn pow(x: f32, y: f32) -> f32 {
    if y == 0.0 || x == 1.0 {
        return 1.0;
    }
    // From 2^24 on each float is an even integer
    let integer = y.abs() >= 16_777_216.0 || y == y as i32 as f32;
    let a = x.abs();
    if x.is_nan() || y.is_nan() || (x < 0.0 && !integer && a.is_finite()) {
        return f32::NAN;
    }
    let magnitude = if a == 1.0 {
        1.0
    } else if a == 0.0 || a.is_infinite() || y.is_infinite() {
        if (a < 1.0) == (y < 0.0) { f32::INFINITY } else { 0.0 }
    } else {
        exp_f64(f64::from(y) * ln_f64(a.into()))
    };
    let odd = integer && y.abs() < 16_777_216.0 && y as i32 & 1 != 0;
    if odd && x.is_sign_negative() { -magnitude } else { magnitude }
}

/// e to the power `x`, rounded to `f32`. `x` is not NaN.
fn exp_f64(x: f64) -> f32 {
    // Outside of this range the result does not fit in an f32
    if x > 89.0 {
        return f32::INFINITY;
    }
    if x < -104.0 {
        return 0.0;
    }
    // e^x = 2^k e^r with |r| <= ln(2) / 2
    let t = x * std::f64::consts::LOG2_E;
    let k = (t + if t < 0.0 { -0.5 } else { 0.5 }) as i32;
    let r = x - f64::from(k) * LN_2_HIGH - f64::from(k) * LN_2_LOW;
    // Taylor series; the first term that is left out is below 1e-17
    let series = (1..=13).rev().fold(1.0, |sum, n| 1.0 + r * sum / f64::from(n));
    (series * f64::from_bits(((1023 + k) as u64) << 52)) as f32
}

/// The natural logarithm of a positive, finite and normal number.
fn ln_f64(x: f64) -> f64 {
    // x = 2^e m with m in [sqrt(2) / 2, sqrt(2)]
    let bits = x.to_bits();
    let mut e = (bits >> 52) as i32 - 1023;
    let mut m = f64::from_bits(bits & 0x000f_ffff_ffff_ffff | 0x3ff0_0000_0000_0000);
    if m > std::f64::consts::SQRT_2 {
        m *= 0.5;
        e += 1;
    }
    // ln(m) = 2 atanh(s) = 2 (s + s^3 / 3 + s^5 / 5 + ...)
    let s = (m - 1.0) / (m + 1.0);
    let s2 = s * s;
    let series = (0..=10).rev().fold(0.0, |sum, n| sum * s2 + 1.0 / f64::from(2 * n + 1));
    f64::from(e) * LN_2_HIGH + (2.0 * s * series + f64::from(e) * LN_2_LOW)
}

#[cfg(test)]
mod tests {
    use super::{exp, pow};

    /// Arguments and correctly rounded results, calculated with 80 digits.
    #[test]
    fn correctly_rounded() {
        for (x, result) in [
            (0xc2cf_cccd, 0x0000_0001),
            (0xc2b0_0000, 0x0041_edc4),
            (0xc1a4_0000, 0x30ab_d1d8),
            (0xc000_0000, 0x3e0a_9555),
            (0xbe80_0000, 0x3f47_5f7d),
            (0xbc88_8889, 0x3f7b_c4c9),
            (0xb22b_cc77, 0x3f80_0000),
            (0x3dcc_cccd, 0x3f8d_763e),
            (0x3f00_0000, 0x3fd3_094c),
            (0x3f80_0000, 0x402d_f854),
            (0x4120_0000, 0x46ac_14ee),
            (0x42b1_6666, 0x7f7a_37fc),
            // Close to the middle between two floats
            (0x4295_1433, 0x7539_cfc8),
            (0x4228_621d, 0x5dd4_83df),
            (0x4277_d404, 0x6c27_2a16),
            (0xc1fa_04d2, 0x28f0_ea69),
        ] {
            assert_eq!(exp(f32::from_bits(x)).to_bits(), result, "exp {x:08x}");
        }
        for (x, y, result) in [
            (0x4000_0000, 0x3f00_0000, 0x3fb5_04f3),
            (0x3f00_0000, 0x3c88_889a, 0x3f7d_0f41),
            (0x3f66_6666, 0x4020_0000, 0x3f44_b80d),
            (0x4120_0000, 0xc053_3333, 0x3a03_621c),
            (0x4040_0000, 0x4188_0000, 0x4cf6_50b8),
            (0x3f7f_ffff, 0x4974_2400, 0x3f71_2fe3),
            (0x3f80_0001, 0xcdee_6b28, 0x1480_c5bd),
            (0x0000_02ca, 0x3ea8_f5c3, 0x2878_b5fb),
            (0x7f61_b1e6, 0x3f7f_be77, 0x7f4e_8f3b),
            (0x3f33_3333, 0x437a_0000, 0x0014_7ce7),
            (0x42f6_e979, 0x40fc_7ae1, 0x5ae1_bf22),
            (0x3e4c_cccd, 0xc25c_6666, 0x7f75_4565),
            // Close to the middle between two floats, where the series of the logarithm is weakest
            (0x3f32_b6ef, 0xc30a_5817, 0x6354_3cf5),
            (0x3fb4_949b, 0x4359_9c16, 0x7583_db7d),
            (0x3f38_dd22, 0xc361_007a, 0x744c_f2b0),
            (0x3fb3_d76b, 0x4326_c581, 0x6861_3458),
            (0x3f39_7bcb, 0xc313_2bd4, 0x61aa_69c5),
            (0x3fb3_9369, 0x434d_f863, 0x71c2_d304),
            (0x3f35_61ca, 0xc367_38b7, 0x78f6_1b7d),
            (0x3fb1_5921, 0xc363_5157, 0x0a05_7bd6),
        ] {
            assert_eq!(pow(f32::from_bits(x), f32::from_bits(y)).to_bits(), result, "pow {x:08x} {y:08x}");
        }
    }

    #[test]
    fn special_values() {
        const INF: f32 = f32::INFINITY;
        const NAN: f32 = f32::NAN;
        let same = |a: f32, b: f32| a.to_bits() == b.to_bits() || a.is_nan() && b.is_nan();
        for (x, result) in [(0.0, 1.0), (-0.0, 1.0), (INF, INF), (-INF, 0.0), (1000.0, INF), (-1000.0, 0.0), (NAN, NAN)]
        {
            assert!(same(exp(x), result), "exp {x}");
        }
        for i in 0..=1000 {
            let x = i as f32 / 1000.0;
            assert!(same(pow(x, 1.0), x), "pow {x} 1");
        }
        for (x, y, result) in [
            (0.0, 2.5, 0.0),
            (-0.0, 3.0, -0.0),
            (-0.0, 2.0, 0.0),
            (0.0, -1.0, INF),
            (-0.0, -3.0, -INF),
            (-0.0, -2.5, INF),
            (0.0, 0.0, 1.0),
            (NAN, 0.0, 1.0),
            (1.0, NAN, 1.0),
            (NAN, 1.0, NAN),
            (2.0, NAN, NAN),
            (-2.0, 0.5, NAN),
            (-2.0, 3.0, -8.0),
            (-2.0, -2.0, 0.25),
            (-1.0, INF, 1.0),
            (-1.0, 16_777_216.0, 1.0),
            (-1.0, 16_777_215.0, -1.0),
            (-1.0, 3.0e9, 1.0),
            (-2.0, INF, INF),
            (-0.5, -INF, INF),
            (0.5, INF, 0.0),
            (2.0, -INF, 0.0),
            (INF, 0.5, INF),
            (INF, -0.5, 0.0),
            (-INF, 3.0, -INF),
            (-INF, -3.0, -0.0),
            (-INF, 0.5, INF),
            (2.0, 200.0, INF),
            (2.0, -200.0, 0.0),
            (-2.0, 201.0, -INF),
            (-2.0, -201.0, -0.0),
            (f32::MAX, f32::MAX, INF),
        ] {
            assert!(same(pow(x, y), result), "pow {x} {y} = {}", pow(x, y));
        }
    }
}
