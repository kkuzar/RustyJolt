// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compute shaders: the interface, and the backend that runs them on the CPU ([`cpu`]).
//!
//! 1. A [`ComputeSystem`] creates shaders, buffers and queues.
//! 2. A [`ComputeQueue`] gets a shader, its buffers by name, and [`dispatch`](ComputeQueue::dispatch). After each dispatch
//!    the shader and all buffers must be set again.
//! 3. [`execute`](ComputeQueue::execute) and [`wait`](ComputeQueue::wait) run the commands, and
//!    [`read_buffer`] reads the results from a read-back buffer.
//!
//! **Buffers are lists of `u32` words.** A type that implements [`ShaderType`] converts itself from and to words, and
//! [`shader_struct!`] implements it for a struct. So no memory is ever seen as another type.
//!
//! **Errors.** The functions of a queue that record commands return nothing, as in C++. The queue keeps the first error,
//! ignores all commands after it, and returns the error from `execute`. After that it can be used again.
//!
//! **Own shaders.** Write the shader with [`cpu_shader!`] and give it to `ComputeSystemCPU::register_shader`. A backend for
//! a GPU loads the shader of the same name from a file.
//!
//! Feature `double-precision`: the double precision types of `rustyjolt-math`.

pub mod cpu;
pub mod hlsl;
mod hlsl_jolt;
mod shader_type;
#[doc(hidden)]
pub mod test_shaders;

pub use shader_type::{ShaderType, View, ViewMut};

use std::any::Any;
use std::fmt::{Display, Formatter};
use std::sync::Arc;

/// The largest number of groups of a dispatch in each direction. It is the limit of WebGPU, and all backends have it.
pub const MAX_THREAD_GROUPS: u32 = 65535;

/// Why something went wrong. The text is for a person.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ComputeError {
    /// This system does not have the backend, or no device for it.
    NotAvailable(String),
    /// The shader does not exist or cannot be compiled.
    Shader(String),
    /// The buffer cannot be created, or it has another type or size than the function needs.
    Buffer(String),
    /// A command of a queue is wrong: a name that the shader does not have, a wrong type of buffer, or no shader.
    Command(String),
    /// The device failed.
    Device(String),
}

impl Display for ComputeError {
    fn fmt(&self, f: &mut Formatter) -> std::fmt::Result {
        let (kind, text) = match self {
            Self::NotAvailable(text) => ("not available", text),
            Self::Shader(text) => ("shader", text),
            Self::Buffer(text) => ("buffer", text),
            Self::Command(text) => ("command", text),
            Self::Device(text) => ("device", text),
        };
        write!(f, "{kind}: {text}")
    }
}

impl std::error::Error for ComputeError {}

/// What a buffer is for. C++: `ComputeBuffer::EType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EBufferType {
    /// The CPU writes it, a shader reads it.
    UploadBuffer,
    /// The queue copies another buffer to it, and the CPU reads it.
    ReadbackBuffer,
    /// The CPU writes it, a shader reads it as constants.
    ConstantBuffer,
    /// It gets its data when it is created, and a shader reads it.
    Buffer,
    /// Shaders read and write it.
    RWBuffer,
}

/// Creates shaders, buffers and queues.
pub trait ComputeSystem: Any + Send + Sync {
    /// Finds the shader `name`. `group_size` must be the size in the shader.
    fn create_compute_shader(&self, name: &str, group_size: [u32; 3]) -> Result<Arc<dyn ComputeShader>, ComputeError>;

    /// Creates a buffer with `size` elements of `stride` words, see also [`create_buffer`]. `data` has all words. Without it
    /// the words are 0; in C++ they are undefined. C++: `CreateComputeBuffer`, where the stride has bytes.
    fn create_compute_buffer(
        &self,
        buffer_type: EBufferType,
        size: usize,
        stride: usize,
        data: Option<&[u32]>,
    ) -> Result<Arc<dyn ComputeBuffer>, ComputeError>;

    /// Creates a queue.
    fn create_compute_queue(&self) -> Result<Box<dyn ComputeQueue>, ComputeError>;
}

/// A shader that a system has loaded.
pub trait ComputeShader: Any + Send + Sync {
    /// The number of threads of a group in x, y and z.
    fn get_group_size(&self) -> [u32; 3];
}

/// Memory for shaders.
pub trait ComputeBuffer: Any + Send + Sync {
    /// What the buffer is for.
    fn get_type(&self) -> EBufferType;

    /// The number of elements.
    fn get_size(&self) -> usize;

    /// The number of words of an element. In C++ it is the number of bytes.
    fn get_stride(&self) -> usize;

    /// Replaces the first words of an upload or constant buffer. The dispatches that are recorded after this call see
    /// them, and those before it do not. C++ forbids the call while the queue has not finished. C++: `Map(EMode::Write)`.
    fn write_words(&self, data: &[u32]) -> Result<(), ComputeError>;

    /// All words of a read-back buffer. Call it after [`ComputeQueue::wait`]. C++: `Map(EMode::Read)`.
    fn read_words(&self) -> Result<Vec<u32>, ComputeError>;

    /// Creates a buffer to which [`ComputeQueue::schedule_readback`] can copy this one. It can be the same memory.
    fn create_read_back_buffer(&self) -> Result<Arc<dyn ComputeBuffer>, ComputeError>;
}

/// Records and runs commands. It keeps all shaders and buffers alive that it needs.
pub trait ComputeQueue: Send {
    /// Selects the shader. This must be done before the buffers are set, and again after each dispatch.
    fn set_shader(&mut self, shader: &Arc<dyn ComputeShader>);

    /// Sets the constants `name` of the shader. `None` is ignored, and then the shader reads zeros. That also holds for
    /// the next two functions.
    fn set_constant_buffer(&mut self, name: &str, buffer: Option<&Arc<dyn ComputeBuffer>>);

    /// Sets a buffer that the shader reads.
    fn set_buffer(&mut self, name: &str, buffer: Option<&Arc<dyn ComputeBuffer>>);

    /// Sets a buffer that the shader reads and writes. No other name of the same dispatch may have this buffer. The
    /// commands before it have finished when the shader runs; C++ can switch that off, but never does.
    fn set_rw_buffer(&mut self, name: &str, buffer: Option<&Arc<dyn ComputeBuffer>>);

    /// Runs the shader with this number of groups in x, y and z, each at most [`MAX_THREAD_GROUPS`].
    fn dispatch(&mut self, thread_groups: [u32; 3]);

    /// Copies `src` to `dst`, which `src` has created with [`ComputeBuffer::create_read_back_buffer`].
    fn schedule_readback(&mut self, dst: &Arc<dyn ComputeBuffer>, src: &Arc<dyn ComputeBuffer>);

    /// Starts the commands. Call [`wait`](Self::wait) before the next command.
    fn execute(&mut self) -> Result<(), ComputeError>;

    /// True when the commands have finished. It does not block, so a browser can use it. Not in C++.
    fn try_wait(&mut self) -> Result<bool, ComputeError>;

    /// Waits until the commands have finished. This is an error where nothing can block, as in a browser.
    fn wait(&mut self) -> Result<(), ComputeError>;

    /// [`execute`](Self::execute), then [`wait`](Self::wait).
    fn execute_and_wait(&mut self) -> Result<(), ComputeError> {
        self.execute()?;
        self.wait()
    }
}

fn to_words<T: ShaderType>(data: &[T]) -> Vec<u32> {
    let mut words = vec![0; data.len() * T::WORDS];
    data.iter().zip(words.chunks_exact_mut(T::WORDS)).for_each(|(value, words)| value.write(words));
    words
}

fn check_stride<T: ShaderType>(buffer: &dyn ComputeBuffer) -> Result<(), ComputeError> {
    if buffer.get_stride() == T::WORDS {
        return Ok(());
    }
    let text = format!("an element has {} words, but the type has {}", buffer.get_stride(), T::WORDS);
    Err(ComputeError::Buffer(text))
}

/// Creates a buffer with `data`.
pub fn create_buffer<T: ShaderType>(
    system: &dyn ComputeSystem,
    buffer_type: EBufferType,
    data: &[T],
) -> Result<Arc<dyn ComputeBuffer>, ComputeError> {
    system.create_compute_buffer(buffer_type, data.len(), T::WORDS, Some(&to_words(data)))
}

/// Creates a buffer with `size` elements in which all words are 0.
pub fn create_empty_buffer<T: ShaderType>(
    system: &dyn ComputeSystem,
    buffer_type: EBufferType,
    size: usize,
) -> Result<Arc<dyn ComputeBuffer>, ComputeError> {
    system.create_compute_buffer(buffer_type, size, T::WORDS, None)
}

/// Replaces the first elements, see [`ComputeBuffer::write_words`].
pub fn write_buffer<T: ShaderType>(buffer: &dyn ComputeBuffer, data: &[T]) -> Result<(), ComputeError> {
    check_stride::<T>(buffer)?;
    buffer.write_words(&to_words(data))
}

/// All elements, see [`ComputeBuffer::read_words`].
pub fn read_buffer<T: ShaderType>(buffer: &dyn ComputeBuffer) -> Result<Vec<T>, ComputeError> {
    check_stride::<T>(buffer)?;
    Ok(buffer.read_words()?.chunks_exact(T::WORDS).map(T::read).collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use hlsl::Float3;
    use std::sync::Mutex;

    struct Words(Mutex<Vec<u32>>, usize);

    impl ComputeBuffer for Words {
        fn get_type(&self) -> EBufferType {
            EBufferType::UploadBuffer
        }

        fn get_size(&self) -> usize {
            self.0.lock().unwrap().len() / self.1
        }

        fn get_stride(&self) -> usize {
            self.1
        }

        fn write_words(&self, data: &[u32]) -> Result<(), ComputeError> {
            self.0.lock().unwrap()[..data.len()].copy_from_slice(data);
            Ok(())
        }

        fn read_words(&self) -> Result<Vec<u32>, ComputeError> {
            Ok(self.0.lock().unwrap().clone())
        }

        fn create_read_back_buffer(&self) -> Result<Arc<dyn ComputeBuffer>, ComputeError> {
            Err(ComputeError::NotAvailable("test".into()))
        }
    }

    struct System;

    impl ComputeSystem for System {
        fn create_compute_shader(&self, name: &str, _: [u32; 3]) -> Result<Arc<dyn ComputeShader>, ComputeError> {
            Err(ComputeError::Shader(name.into()))
        }

        fn create_compute_buffer(
            &self,
            _: EBufferType,
            size: usize,
            stride: usize,
            data: Option<&[u32]>,
        ) -> Result<Arc<dyn ComputeBuffer>, ComputeError> {
            let words = data.map_or(vec![0; size * stride], <[u32]>::to_vec);
            assert_eq!(words.len(), size * stride);
            Ok(Arc::new(Words(Mutex::new(words), stride)))
        }

        fn create_compute_queue(&self) -> Result<Box<dyn ComputeQueue>, ComputeError> {
            Err(ComputeError::NotAvailable("test".into()))
        }
    }

    #[test]
    fn typed_buffers() {
        let [a, b] = [Float3::new(1.0, -0.0, 3.0), Float3::new(4.0, 5.0, 6.0)];
        let buffer = create_buffer(&System, EBufferType::UploadBuffer, &[a, b]).unwrap();
        assert_eq!((buffer.get_size(), buffer.get_stride()), (2, 3));
        assert_eq!(buffer.read_words().unwrap(), [1.0_f32, -0.0, 3.0, 4.0, 5.0, 6.0].map(f32::to_bits));

        write_buffer(&*buffer, &[b]).unwrap();
        assert_eq!(read_buffer::<Float3>(&*buffer).unwrap(), [b, b]);
        assert!(matches!(read_buffer::<u32>(&*buffer), Err(ComputeError::Buffer(_))));
        assert!(matches!(write_buffer(&*buffer, &[1_u32]), Err(ComputeError::Buffer(_))));

        let buffer = create_empty_buffer::<Float3>(&System, EBufferType::RWBuffer, 2).unwrap();
        assert_eq!(read_buffer::<Float3>(&*buffer).unwrap(), [Float3::default(); 2]);
    }

    #[test]
    fn errors_have_a_text() {
        assert_eq!(ComputeError::Shader("HairTeleport".into()).to_string(), "shader: HairTeleport");
    }
}
