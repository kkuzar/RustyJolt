// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::cpu::CpuShader;
use crate::{ComputeBuffer, ComputeError, ComputeQueue, ComputeShader, ComputeSystem, EBufferType};
use std::sync::Arc;

/// Runs shaders on the CPU. Register the shaders before the system is shared.
#[derive(Default)]
pub struct ComputeSystemCPU {}

impl ComputeSystemCPU {
    /// Makes `shader` known. It replaces a shader with the same name.
    pub fn register_shader(&mut self, shader: CpuShader) {
        todo!()
    }
}

impl ComputeSystem for ComputeSystemCPU {
    fn create_compute_shader(&self, name: &str, group_size: [u32; 3]) -> Result<Arc<dyn ComputeShader>, ComputeError> {
        todo!()
    }

    fn create_compute_buffer(
        &self,
        buffer_type: EBufferType,
        size: usize,
        stride: usize,
        data: Option<&[u32]>,
    ) -> Result<Arc<dyn ComputeBuffer>, ComputeError> {
        todo!()
    }

    fn create_compute_queue(&self) -> Result<Box<dyn ComputeQueue>, ComputeError> {
        todo!()
    }
}
