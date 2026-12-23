// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `TestComputeCPU`

use crate::run_tests::run_tests;
use rustyjolt_compute::ComputeSystem;
use rustyjolt_compute::cpu::ComputeSystemCPU;
use rustyjolt_compute::test_shaders::{TestCompute, TestCompute2};
use std::any::Any;

// CPP: ComputeTests::TestComputeCPU
#[test]
fn test_compute_cpu() {
    let mut compute_system = ComputeSystemCPU::default();
    {
        let system: &dyn ComputeSystem = &compute_system;
        let any: &dyn Any = system;
        assert!(any.is::<ComputeSystemCPU>());
        // C++ uses `ShapeSettings` of the physics here; any other type has the same meaning
        assert!(!any.is::<rustyjolt_math::Vec3>());
    }

    compute_system.register_shader(TestCompute::SHADER);
    compute_system.register_shader(TestCompute2::SHADER);
    run_tests(&compute_system);
}
