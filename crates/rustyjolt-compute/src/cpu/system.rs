// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `ComputeSystemCPU` and `ComputeShaderCPU`

use super::buffer::ComputeBufferCPU;
use super::queue::ComputeQueueCPU;
use crate::cpu::CpuShader;
use crate::{ComputeBuffer, ComputeError, ComputeQueue, ComputeShader, ComputeSystem, EBufferType};
use std::collections::BTreeMap;
use std::sync::Arc;

/// Runs shaders on the CPU. Register the shaders before the system is shared.
#[derive(Default)]
pub struct ComputeSystemCPU {
    shaders: BTreeMap<&'static str, CpuShader>,
}

impl ComputeSystemCPU {
    /// Makes `shader` known. It replaces a shader with the same name.
    pub fn register_shader(&mut self, shader: CpuShader) {
        self.shaders.insert(shader.name, shader);
    }
}

pub(super) struct ComputeShaderCPU(pub(super) CpuShader);

impl ComputeShader for ComputeShaderCPU {
    fn get_group_size(&self) -> [u32; 3] {
        self.0.group_size
    }
}

impl ComputeSystem for ComputeSystemCPU {
    fn create_compute_shader(&self, name: &str, group_size: [u32; 3]) -> Result<Arc<dyn ComputeShader>, ComputeError> {
        let shader = self.shaders.get(name).ok_or_else(|| ComputeError::Shader(format!("{name} is not registered")))?;
        if shader.group_size != group_size {
            let text = format!("{name} has the group size {:?}, not {group_size:?}", shader.group_size);
            return Err(ComputeError::Shader(text));
        }
        Ok(Arc::new(ComputeShaderCPU(*shader)))
    }

    fn create_compute_buffer(
        &self,
        buffer_type: EBufferType,
        size: usize,
        stride: usize,
        data: Option<&[u32]>,
    ) -> Result<Arc<dyn ComputeBuffer>, ComputeError> {
        Ok(Arc::new(ComputeBufferCPU::new(buffer_type, size, stride, data)?))
    }

    fn create_compute_queue(&self) -> Result<Box<dyn ComputeQueue>, ComputeError> {
        Ok(Box::<ComputeQueueCPU>::default())
    }
}
