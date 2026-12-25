// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `ComputeBufferWGPU`

use crate::{Gpu, checked};
use rustyjolt_compute::{ComputeBuffer, ComputeError, EBufferType};
use rustyjolt_core::sync::{Mutex, lock};
use std::sync::Arc;
use wgpu::BufferUsages;

struct Memory {
    buffer: wgpu::Buffer,
    /// The words that the CPU wrote or that it can read. Empty for the other types.
    words: Vec<u32>,
}

pub(crate) struct ComputeBufferWGPU {
    pub(crate) gpu: Arc<Gpu>,
    pub(crate) buffer_type: EBufferType,
    size: usize,
    stride: usize,
    memory: Mutex<Memory>,
}

impl ComputeBufferWGPU {
    pub(crate) fn new(
        gpu: Arc<Gpu>,
        buffer_type: EBufferType,
        size: usize,
        stride: usize,
        data: Option<&[u32]>,
    ) -> Result<Self, ComputeError> {
        let error = |what: &str| ComputeError::Buffer(format!("{size} elements of {stride} words: {what}"));
        if stride == 0 {
            return Err(error("an element has no words"));
        }
        let len = size.checked_mul(stride).ok_or_else(|| error("too large"))?;
        if data.is_some_and(|data| data.len() != len) {
            return Err(error("the data has another number of words"));
        }
        // A shader needs at least one element, and constants a multiple of 16 bytes
        let bytes = len.max(stride).checked_mul(4).and_then(|n| n.checked_next_multiple_of(16));
        let bytes = bytes.ok_or_else(|| error("too large"))?;
        let buffer = create(&gpu, buffer_type, bytes as u64, data.unwrap_or_default())?;
        let words = match buffer_type {
            EBufferType::Buffer | EBufferType::RWBuffer => Vec::new(),
            _ => data.map_or_else(|| vec![0; len], <[u32]>::to_vec),
        };
        Ok(Self { gpu, buffer_type, size, stride, memory: Mutex::new(Memory { buffer, words }) })
    }

    pub(crate) fn get(&self) -> wgpu::Buffer {
        lock(&self.memory).buffer.clone()
    }

    /// Takes the words of a read-back buffer that is mapped.
    pub(crate) fn read_back(&self) -> Result<(), wgpu::MapRangeError> {
        let Memory { buffer, words } = &mut *lock(&self.memory);
        let view = buffer.get_mapped_range(..)?;
        words.iter_mut().zip(view.as_chunks().0).for_each(|(to, from)| *to = u32::from_le_bytes(*from));
        Ok(())
    }
}

/// New memory of `size` bytes that starts with `words`. The rest is 0.
fn create(gpu: &Gpu, buffer_type: EBufferType, size: u64, words: &[u32]) -> Result<wgpu::Buffer, ComputeError> {
    let usage = match buffer_type {
        EBufferType::ConstantBuffer => BufferUsages::UNIFORM | BufferUsages::COPY_SRC,
        EBufferType::ReadbackBuffer => BufferUsages::MAP_READ,
        _ => BufferUsages::STORAGE | BufferUsages::COPY_SRC,
    };
    let usage = usage | BufferUsages::COPY_DST;
    checked(&gpu.device, || {
        let buffer =
            gpu.device.create_buffer(&wgpu::BufferDescriptor { label: None, size, usage, mapped_at_creation: false });
        let bytes: Vec<u8> = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        gpu.queue.write_buffer(&buffer, 0, &bytes);
        buffer
    })
    .map_err(ComputeError::Buffer)
}

impl ComputeBuffer for ComputeBufferWGPU {
    fn get_type(&self) -> EBufferType {
        self.buffer_type
    }

    fn get_size(&self) -> usize {
        self.size
    }

    fn get_stride(&self) -> usize {
        self.stride
    }

    /// The commands that are recorded keep the old memory, so they do not see the new words.
    fn write_words(&self, data: &[u32]) -> Result<(), ComputeError> {
        if !matches!(self.buffer_type, EBufferType::UploadBuffer | EBufferType::ConstantBuffer) {
            let text = format!("a buffer of type {:?} cannot be written", self.buffer_type);
            return Err(ComputeError::Buffer(text));
        }
        let mut memory = lock(&self.memory);
        let mut words = memory.words.clone();
        let Some(to) = words.get_mut(..data.len()) else {
            return Err(ComputeError::Buffer(format!("{} words do not fit in {}", data.len(), words.len())));
        };
        to.copy_from_slice(data);
        let buffer = create(&self.gpu, self.buffer_type, memory.buffer.size(), &words)?;
        *memory = Memory { buffer, words };
        Ok(())
    }

    fn read_words(&self) -> Result<Vec<u32>, ComputeError> {
        if self.buffer_type != EBufferType::ReadbackBuffer {
            let text = format!("a buffer of type {:?} cannot be read", self.buffer_type);
            return Err(ComputeError::Buffer(text));
        }
        Ok(lock(&self.memory).words.clone())
    }

    fn create_read_back_buffer(&self) -> Result<Arc<dyn ComputeBuffer>, ComputeError> {
        Ok(Arc::new(Self::new(self.gpu.clone(), EBufferType::ReadbackBuffer, self.size, self.stride, None)?))
    }
}
