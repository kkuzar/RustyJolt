// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Perlin noise, `TestFramework/External/Perlin.h`. That is `stb_perlin.h` v0.3 by Sean Barrett, in the public domain. The samples do
//! not use its fractal noise.
//!
//! The `wrap` arguments make noise that repeats. They must be powers of two, or 0 to not care: it always repeats after
//! 256.

/// C++ has a second copy after it, so that an index up to 510 needs no mask.
#[rustfmt::skip]
const TABLE: [u8; 256] = [
    23, 125, 161, 52, 103, 117, 70, 37, 247, 101, 203, 169, 124, 126, 44, 123,
    152, 238, 145, 45, 171, 114, 253, 10, 192, 136, 4, 157, 249, 30, 35, 72,
    175, 63, 77, 90, 181, 16, 96, 111, 133, 104, 75, 162, 93, 56, 66, 240,
    8, 50, 84, 229, 49, 210, 173, 239, 141, 1, 87, 18, 2, 198, 143, 57,
    225, 160, 58, 217, 168, 206, 245, 204, 199, 6, 73, 60, 20, 230, 211, 233,
    94, 200, 88, 9, 74, 155, 33, 15, 219, 130, 226, 202, 83, 236, 42, 172,
    165, 218, 55, 222, 46, 107, 98, 154, 109, 67, 196, 178, 127, 158, 13, 243,
    65, 79, 166, 248, 25, 224, 115, 80, 68, 51, 184, 128, 232, 208, 151, 122,
    26, 212, 105, 43, 179, 213, 235, 148, 146, 89, 14, 195, 28, 78, 112, 76,
    250, 47, 24, 251, 140, 108, 186, 190, 228, 170, 183, 139, 39, 188, 244, 246,
    132, 48, 119, 144, 180, 138, 134, 193, 82, 182, 120, 121, 86, 220, 209, 3,
    91, 241, 149, 85, 205, 150, 113, 216, 31, 100, 41, 164, 177, 214, 153, 231,
    38, 71, 185, 174, 97, 201, 29, 95, 7, 92, 54, 254, 191, 118, 34, 221,
    131, 11, 163, 99, 234, 81, 227, 147, 156, 176, 17, 142, 69, 12, 110, 62,
    27, 255, 0, 194, 59, 116, 242, 252, 19, 21, 187, 53, 207, 129, 64, 135,
    61, 40, 167, 237, 102, 223, 106, 159, 197, 189, 215, 137, 36, 32, 22, 5,
];

#[rustfmt::skip]
const BASIS: [[f32; 3]; 12] = [
    [1.0, 1.0, 0.0], [-1.0, 1.0, 0.0], [1.0, -1.0, 0.0], [-1.0, -1.0, 0.0],
    [1.0, 0.0, 1.0], [-1.0, 0.0, 1.0], [1.0, 0.0, -1.0], [-1.0, 0.0, -1.0],
    [0.0, 1.0, 1.0], [0.0, -1.0, 1.0], [0.0, 1.0, -1.0], [0.0, -1.0, -1.0],
];

fn table(index: i32) -> i32 {
    TABLE[(index & 255) as usize].into()
}

fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

fn ease(a: f32) -> f32 {
    ((a * 6.0 - 15.0) * a + 10.0) * a * a * a
}

fn fast_floor(a: f32) -> i32 {
    let i = a as i32;
    if a < i as f32 { i - 1 } else { i }
}

fn grad(hash: i32, x: f32, y: f32, z: f32) -> f32 {
    // The gradient has 12 cases, so of 64 values some get 5 and some 6
    let index = match hash & 63 {
        i @ 0..12 => i,
        12 => 0,
        13 => 9,
        14 => 1,
        15 => 11,
        i => (i - 16) % 12,
    };
    let g = BASIS[index as usize];
    g[0] * x + g[1] * y + g[2] * z
}

/// A value around 0 that changes smoothly, and is 0 at whole numbers. C++: `PerlinNoise3`.
pub fn perlin_noise3(x: f32, y: f32, z: f32, x_wrap: i32, y_wrap: i32, z_wrap: i32) -> f32 {
    let axis = |a: f32, wrap: i32| {
        let (floor, mask) = (fast_floor(a), wrap.wrapping_sub(1) & 255);
        (a - floor as f32, [floor & mask, floor.wrapping_add(1) & mask])
    };
    let (x, xi) = axis(x, x_wrap);
    let (y, yi) = axis(y, y_wrap);
    let (z, zi) = axis(z, z_wrap);
    let (u, v, w) = (ease(x), ease(y), ease(z));
    let line = |i: usize, j: usize| {
        let r = table(table(xi[i]) + yi[j]);
        let n = |k: usize| grad(table(r + zi[k]), x - i as f32, y - j as f32, z - k as f32);
        lerp(n(0), n(1), w)
    };
    let plane = |i: usize| lerp(line(i, 0), line(i, 1), v);
    lerp(plane(0), plane(1), u)
}
