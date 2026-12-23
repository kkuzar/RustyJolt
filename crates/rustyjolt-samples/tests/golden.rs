// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the functions that replace the C++ standard library, and the noise. The module is `oracle/src/Samples.cpp`.

use rustyjolt_samples::perlin_noise3;
use rustyjolt_samples::random::*;
use rustyjolt_testkit::Golden;

#[test]
fn portable() {
    let golden = Golden::load("samples.portable");
    golden.check("integers", |i, o| {
        let mut random = Random::new(i.u32());
        let (min, max) = (i.i32(), i.i32());
        (0..8).for_each(|_| o.u32(uniform_int(&mut random, min, max) as u32));
        let mut list: Vec<u32> = (1..=i.u32()).rev().collect();
        shuffle(&mut list, &mut random);
        o.u32s(&list);
        o.u32(random.bits());
    });
    golden.check("exp_pow", |i, o| {
        let [x, y, z] = i.f32s();
        o.f32s(&[exp(x), exp(y), pow(z, y), pow(1.0, x), exp(0.0)]);
    });
    golden.check("noise", |i, o| {
        let [x, y, z] = i.f32s();
        let wrap = [0; 3].map(|_| i.i32() * (1 << i.i32()));
        let noise = |x, y, z| perlin_noise3(x, y, z, 256, 256, 256);
        o.f32s(&[noise(x, y, z), perlin_noise3(x, y, z, wrap[0], wrap[1], wrap[2])]);
        o.f32s(&[noise(x, 0.0, z), noise(x.floor(), y, z.floor())]);
    });
}
