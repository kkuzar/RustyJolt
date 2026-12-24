// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `ComputeTests.cpp`. A backend that this system cannot have must give an error; CI has a system for each backend.

#[path = "../../../rustyjolt-compute/tests/cpp/run_tests.rs"]
mod run_tests;

use rustyjolt_compute::cpu::ComputeSystemCPU;
use rustyjolt_compute::{ComputeError, ComputeSystem};
use rustyjolt_compute_wgpu::{ComputeSystemWGPU, wgpu::Backends};
use std::any::Any;

fn test(backend: Backends, must_exist: bool) {
    match ComputeSystemWGPU::create(backend) {
        Ok(compute_system) => {
            println!("{:?}", compute_system.get_device().adapter_info());
            let system: &dyn ComputeSystem = &compute_system;
            let any: &dyn Any = system;
            assert!(any.is::<ComputeSystemWGPU>());
            assert!(!any.is::<ComputeSystemCPU>());
            run_tests::run_tests(system);
        }
        Err(error) => {
            assert!(!must_exist, "{error}");
            assert!(matches!(error, ComputeError::NotAvailable(_)));
        }
    }
}

// CPP: ComputeTests::TestComputeDX12
#[test]
fn test_compute_dx12() {
    test(Backends::DX12, cfg!(windows));
}

// CPP: ComputeTests::TestComputeMTL
#[test]
fn test_compute_mtl() {
    test(Backends::METAL, cfg!(target_os = "macos"));
}

// CPP: ComputeTests::TestComputeVK
#[test]
fn test_compute_vk() {
    test(Backends::VULKAN, cfg!(target_os = "linux"));
}
