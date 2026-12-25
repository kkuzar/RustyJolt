// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `HairTests.cpp`

#[allow(dead_code)]
#[path = "../../../rustyjolt-physics/tests/cpp/hair_tests/common.rs"]
mod common;
#[allow(dead_code, unexpected_cfgs)]
#[path = "../../../rustyjolt-physics/tests/common/hair_scenes.rs"]
mod hair_scenes;
#[path = "../../../rustyjolt-physics/tests/cpp/hair_tests/run_tests.rs"]
mod run_tests;

use hair_scenes::*;
use rustyjolt_compute::{ComputeSystem, cpu::ComputeSystemCPU};
use rustyjolt_compute_wgpu::{ComputeSystemWGPU, wgpu::Backends};
use rustyjolt_math::Vec3;
use rustyjolt_physics::hair::{HairShaders, hair_register_shaders};

// CPP: HairTests::TestHairGPU
#[test]
fn test_hair_gpu() {
    // C++ passes without a GPU
    run_tests::run_tests(&ComputeSystemWGPU::create(Backends::all()).unwrap());
}

/// Uses all shaders of the hair, for 60 steps. The largest difference that was measured is 0.4 mm on Metal; hair moves far
/// more in that time. C++ has no such test.
#[test]
fn gpu_is_close_to_cpu() {
    let gpu = ComputeSystemWGPU::create(Backends::all()).unwrap();
    let mut cpu = ComputeSystemCPU::default();
    hair_register_shaders(&mut cpu);
    let [gpu_shaders, cpu_shaders] = [&gpu as &dyn ComputeSystem, &cpu].map(|s| HairShaders::new(s).unwrap());
    let mut max = 0.0;
    for (features, seeds) in [
        (MOVES, 8),
        (POSE_ONLY | MOVES | SKIN, 8),
        (GRID, 8),
        (SKIN | GRID | HULLS, 8),
        (CHANGES | TIMES | MOVES | SKIN | GRID | HULLS, 8),
        // More than one thread group
        (LARGE | MOVES | SKIN | GRID | HULLS, 2),
    ] {
        for seed in 0..seeds {
            let on_gpu = update(seed, features, &gpu, &gpu_shaders);
            assert!(on_gpu == update(seed, features, &gpu, &gpu_shaders), "not the same twice");
            let on_cpu = update(seed, features, &cpu, &cpu_shaders);
            for (a, b) in on_gpu.1.iter().zip(&on_cpu.1) {
                let distance = (Vec3::from(*a) - Vec3::from(*b)).length();
                assert!(distance < 1.0e-3, "features {features}, seed {seed}: {distance} m");
                max = if distance > max { distance } else { max };
            }
        }
    }
    println!("largest distance {max:e} m");
}
