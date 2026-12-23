// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `HairTests.cpp`

mod common;
mod run_tests;
mod settings;
mod strands;

use rustyjolt_compute::cpu::ComputeSystemCPU;
use rustyjolt_physics::hair::hair_register_shaders;

// CPP: HairTests::TestHairCPU
#[test]
fn test_hair_cpu() {
    let mut compute_system = ComputeSystemCPU::default();
    hair_register_shaders(&mut compute_system);
    run_tests::run_tests(&compute_system);
}
