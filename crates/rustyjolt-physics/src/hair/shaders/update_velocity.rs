// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::hair::shaders::{HairUpdateVelocity, HairUpdateVelocityIntegrate};
use rustyjolt_compute::cpu::Threads;

pub(super) fn update_velocity(s: &mut HairUpdateVelocity, threads: Threads) {
    todo!()
}

pub(super) fn update_velocity_integrate(s: &mut HairUpdateVelocityIntegrate, threads: Threads) {
    todo!()
}
