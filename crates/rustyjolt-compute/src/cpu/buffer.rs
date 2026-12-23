// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `ComputeBufferCPU`

use crate::{ComputeBuffer, ComputeError, EBufferType};
use rustyjolt_core::sync::{RwLock, RwLockReadGuard, RwLockWriteGuard};
use std::sync::{Arc, PoisonError};

/// The words of a buffer. A lock is for all of them, so nobody sees half an element.
///
/// **Order of the locks:** a thread that holds the lock of one memory only waits for a memory at a higher address. So no
/// two threads can wait for each other. A shader must not call a function of a buffer.
pub(super) struct Memory(RwLock<Vec<u32>>);

impl Memory {
    // A shader that panics leaves words that are still words: the poison means nothing
    pub(super) fn read(&self) -> RwLockReadGuard<'_, Vec<u32>> {
        self.0.read().unwrap_or_else(PoisonError::into_inner)
    }

    pub(super) fn write(&self) -> RwLockWriteGuard<'_, Vec<u32>> {
        self.0.write().unwrap_or_else(PoisonError::into_inner)
    }
}

pub(super) struct ComputeBufferCPU {
    pub(super) buffer_type: EBufferType,
    size: usize,
    stride: usize,
    /// A read-back buffer has the memory of its source, as in C++.
    pub(super) memory: Arc<Memory>,
}

impl ComputeBufferCPU {
    pub(super) fn new(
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
        let mut words = Vec::new();
        words.try_reserve_exact(len).map_err(|_| error("no memory"))?;
        match data {
            Some(data) => words.extend_from_slice(data),
            None => words.resize(len, 0),
        }
        Ok(Self { buffer_type, size, stride, memory: Arc::new(Memory(RwLock::new(words))) })
    }
}

impl ComputeBuffer for ComputeBufferCPU {
    fn get_type(&self) -> EBufferType {
        self.buffer_type
    }

    fn get_size(&self) -> usize {
        self.size
    }

    fn get_stride(&self) -> usize {
        self.stride
    }

    fn write_words(&self, data: &[u32]) -> Result<(), ComputeError> {
        if !matches!(self.buffer_type, EBufferType::UploadBuffer | EBufferType::ConstantBuffer) {
            let text = format!("a buffer of type {:?} cannot be written", self.buffer_type);
            return Err(ComputeError::Buffer(text));
        }
        let mut words = self.memory.write();
        let len = words.len();
        let Some(to) = words.get_mut(..data.len()) else {
            return Err(ComputeError::Buffer(format!("{} words do not fit in {len}", data.len())));
        };
        to.copy_from_slice(data);
        Ok(())
    }

    fn read_words(&self) -> Result<Vec<u32>, ComputeError> {
        if self.buffer_type != EBufferType::ReadbackBuffer {
            let text = format!("a buffer of type {:?} cannot be read", self.buffer_type);
            return Err(ComputeError::Buffer(text));
        }
        Ok(self.memory.read().clone())
    }

    fn create_read_back_buffer(&self) -> Result<Arc<dyn ComputeBuffer>, ComputeError> {
        let &Self { size, stride, ref memory, .. } = self;
        Ok(Arc::new(Self { buffer_type: EBufferType::ReadbackBuffer, size, stride, memory: memory.clone() }))
    }
}
