// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The backend of [`rustyjolt_compute`] for a GPU, with [`wgpu`]: Vulkan, Metal and DirectX 12.
//!
//! [`ComputeSystemWGPU`] has the shaders of the hair. It works on the device of the application, so that
//! [`ComputeSystemWGPU::get_buffer`] gives a buffer that the application can render, without a copy.
//!
//! The results are not bit-equal to those of the CPU, and a shader that reads out of range can get another element, not
//! 0. A read-write buffer that is not bound has one element, so a shader can read back what it wrote in the same dispatch.
//!
//! After a dispatch with a wrong size of a buffer, or a loss of the device, [`ComputeQueue::execute`] or
//! [`ComputeQueue::wait`] returns the error. wgpu panics when it finds the loss while it waits. The queue catches this,
//! but it cannot with `panic = "abort"`.
//!
//! The files in `shaders/` are made from the HLSL of Jolt with `cargo xtask wgsl`.
//!
//! [`ComputeQueue::execute`]: rustyjolt_compute::ComputeQueue::execute
//! [`ComputeQueue::wait`]: rustyjolt_compute::ComputeQueue::wait

mod buffer;
mod queue;
mod system;

pub use system::ComputeSystemWGPU;
pub use wgpu;

/// The device of a system. Its address says to which system a buffer or a shader belongs: wgpu compares only numbers that
/// are the same in two instances, and then uses another buffer without an error.
struct Gpu {
    device: wgpu::Device,
    queue: wgpu::Queue,
}

/// Runs `f` and returns the first error of wgpu. Without this, the error goes to a callback of the application or panics.
fn checked<T>(device: &wgpu::Device, f: impl FnOnce() -> T) -> Result<T, String> {
    use wgpu::ErrorFilter::{Internal, OutOfMemory, Validation};
    let scopes = [Validation, OutOfMemory, Internal].map(|filter| device.push_error_scope(filter));
    let value = f();
    let error = scopes.into_iter().rev().fold(None, |error, scope| error.or(pollster::block_on(scope.pop())));
    error.map_or(Ok(value), |error| Err(error.to_string()))
}
