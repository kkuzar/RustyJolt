// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::hair::shaders::{HairGridAccumulate, HairGridClear, HairGridNormalize};
use rustyjolt_compute::cpu::Threads;

pub(super) fn clear(s: &mut HairGridClear, threads: Threads) {
    todo!()
}

pub(super) fn accumulate(s: &mut HairGridAccumulate, threads: Threads) {
    todo!()
}

pub(super) fn normalize(s: &mut HairGridNormalize, threads: Threads) {
    todo!()
}
