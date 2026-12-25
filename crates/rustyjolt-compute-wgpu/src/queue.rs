// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `ComputeQueueWGPU`

use crate::buffer::ComputeBufferWGPU;
use crate::system::ComputeShaderWGPU;
use crate::{Gpu, checked};
use rustyjolt_compute::cpu::EBindingType;
use rustyjolt_compute::{ComputeBuffer, ComputeError, ComputeQueue, ComputeShader, EBufferType, MAX_THREAD_GROUPS};
use std::any::Any;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, mpsc};
use std::time::Duration;
use wgpu::{BindGroupDescriptor, BindGroupEntry, BufferUsages, PollError, PollStatus, PollType};

enum Command {
    /// The buffers have the order of the bindings of the shader.
    Dispatch(Arc<ComputeShaderWGPU>, Vec<Option<wgpu::Buffer>>, [u32; 3]),
    /// From, to
    Copy(wgpu::Buffer, wgpu::Buffer),
}

/// What `wait` waits for.
struct Executing {
    submission: wgpu::SubmissionIndex,
    /// Gets a message when the commands have finished, and one for each read-back buffer.
    finished: mpsc::Receiver<()>,
    missing: usize,
    readbacks: Vec<Arc<ComputeBufferWGPU>>,
}

/// Only keeps the commands. `execute` encodes them, because the error scopes of wgpu belong to one thread.
pub(crate) struct ComputeQueueWGPU {
    gpu: Arc<Gpu>,
    shader: Option<Arc<ComputeShaderWGPU>>,
    /// One for each binding of the shader.
    bound: Vec<Option<Arc<ComputeBufferWGPU>>>,
    commands: Vec<Command>,
    /// The destinations of the recorded copies, each once.
    readbacks: Vec<Arc<ComputeBufferWGPU>>,
    executing: Option<Executing>,
    error: Option<ComputeError>,
}

fn error(text: impl Into<String>) -> ComputeError {
    ComputeError::Command(text.into())
}

/// wgpu panics when it finds here that the device is lost.
fn poll_device(device: &wgpu::Device, poll_type: PollType) -> Result<Result<PollStatus, PollError>, String> {
    catch_unwind(AssertUnwindSafe(|| device.poll(poll_type))).map_err(|_| "the device is lost".into())
}

impl ComputeQueueWGPU {
    pub(crate) fn new(gpu: Arc<Gpu>) -> Self {
        let (bound, commands, readbacks) = Default::default();
        Self { gpu, shader: None, bound, commands, readbacks, executing: None, error: None }
    }

    fn own_buffer(&self, buffer: &Arc<dyn ComputeBuffer>) -> Result<Arc<ComputeBufferWGPU>, ComputeError> {
        let any: Arc<dyn Any + Send + Sync> = buffer.clone();
        let buffer = any.downcast::<ComputeBufferWGPU>().ok().filter(|buffer| Arc::ptr_eq(&buffer.gpu, &self.gpu));
        buffer.ok_or_else(|| error("the buffer is not from the system of the queue"))
    }

    /// Records a command, unless one before it has failed.
    fn record(&mut self, command: impl FnOnce(&mut Self) -> Result<(), ComputeError>) {
        if self.error.is_none() {
            self.error = command(self).err();
        }
    }

    fn bind(&mut self, name: &str, buffer: Option<&Arc<dyn ComputeBuffer>>, binding_type: EBindingType) {
        let Some(buffer) = buffer else { return };
        self.record(|queue| {
            let shader = queue.shader.as_ref().ok_or_else(|| error(format!("{name} is set before the shader")))?;
            let index = shader.bindings.iter().position(|b| b.name == name && b.binding_type == binding_type);
            let index = index.ok_or_else(|| error(format!("{} has no {binding_type:?} {name}", shader.name)))?;
            let buffer = queue.own_buffer(buffer)?;
            if !binding_type.accepts(buffer.buffer_type) {
                return Err(error(format!("{name} cannot be a buffer of type {:?}", buffer.buffer_type)));
            }
            queue.bound[index] = Some(buffer);
            Ok(())
        });
    }

    fn encode(&self, commands: &[Command]) -> wgpu::CommandBuffer {
        let mut encoder = self.gpu.device.create_command_encoder(&Default::default());
        // wgpu orders the dispatches of one pass, so only a copy ends it
        let mut pass = None;
        for command in commands {
            match command {
                Command::Dispatch(shader, buffers, [x, y, z]) => {
                    let zeros = |size: u32| {
                        self.gpu.device.create_buffer(&wgpu::BufferDescriptor {
                            label: None,
                            size: u64::from(size).next_multiple_of(16),
                            usage: BufferUsages::STORAGE | BufferUsages::UNIFORM,
                            mapped_at_creation: false,
                        })
                    };
                    let buffers = shader.bindings.iter().zip(buffers);
                    let buffers: Vec<_> =
                        buffers.map(|(b, buffer)| (b.index, buffer.clone().unwrap_or_else(|| zeros(b.size)))).collect();
                    let entries: Vec<_> = buffers
                        .iter()
                        .map(|(binding, buffer)| BindGroupEntry {
                            binding: *binding,
                            resource: buffer.as_entire_binding(),
                        })
                        .collect();
                    let layout = &shader.pipeline.get_bind_group_layout(0);
                    let group = self.gpu.device.create_bind_group(&BindGroupDescriptor {
                        label: None,
                        layout,
                        entries: &entries,
                    });
                    let pass =
                        pass.get_or_insert_with(|| encoder.begin_compute_pass(&Default::default()).forget_lifetime());
                    pass.set_pipeline(&shader.pipeline);
                    pass.set_bind_group(0, &group, &[]);
                    pass.dispatch_workgroups(*x, *y, *z);
                }
                Command::Copy(from, to) => {
                    pass = None;
                    encoder.copy_buffer_to_buffer(from, 0, to, 0, None);
                }
            }
        }
        drop(pass);
        encoder.finish()
    }

    /// True when the commands have finished. Then the read-back buffers have their words.
    fn poll(&mut self, wait: bool) -> Result<bool, ComputeError> {
        let Some(executing) = &mut self.executing else { return Ok(true) };
        let submission_index = Some(executing.submission.clone());
        let poll_type = if wait { PollType::Wait { submission_index, timeout: None } } else { PollType::Poll };
        let polled = poll_device(&self.gpu.device, poll_type).and_then(|polled| polled.map_err(|e| e.to_string()));
        executing.missing -= executing.finished.try_iter().count();
        if polled.is_ok() && executing.missing > 0 && !wait {
            return Ok(false);
        }
        let readbacks = std::mem::take(&mut executing.readbacks);
        self.executing = None;
        let result = checked(&self.gpu.device, || {
            let mut result = polled.map(|_| ());
            for buffer in readbacks {
                result = result.and(buffer.read_back().map_err(|e| e.to_string()));
                buffer.get().unmap();
            }
            result
        });
        result.flatten().map_err(ComputeError::Device)?;
        Ok(true)
    }
}

impl Drop for ComputeQueueWGPU {
    /// Otherwise the read-back buffers stay mapped. A second panic would abort.
    fn drop(&mut self) {
        if !std::thread::panicking() {
            let _ = self.poll(true);
        }
    }
}

impl ComputeQueue for ComputeQueueWGPU {
    fn set_shader(&mut self, shader: &Arc<dyn ComputeShader>) {
        self.record(|queue| {
            let any: Arc<dyn Any + Send + Sync> = shader.clone();
            let shader = any.downcast::<ComputeShaderWGPU>().ok().filter(|shader| Arc::ptr_eq(&shader.gpu, &queue.gpu));
            let shader = shader.ok_or_else(|| error("the shader is not from the system of the queue"))?;
            queue.bound.clear();
            queue.bound.resize(shader.bindings.len(), None);
            queue.shader = Some(shader);
            Ok(())
        });
    }

    fn set_constant_buffer(&mut self, name: &str, buffer: Option<&Arc<dyn ComputeBuffer>>) {
        self.bind(name, buffer, EBindingType::ConstantBuffer);
    }

    fn set_buffer(&mut self, name: &str, buffer: Option<&Arc<dyn ComputeBuffer>>) {
        self.bind(name, buffer, EBindingType::Buffer);
    }

    fn set_rw_buffer(&mut self, name: &str, buffer: Option<&Arc<dyn ComputeBuffer>>) {
        self.bind(name, buffer, EBindingType::RWBuffer);
    }

    fn dispatch(&mut self, thread_groups: [u32; 3]) {
        self.record(|queue| {
            let shader = queue.shader.take().ok_or_else(|| error("dispatch without a shader"))?;
            if let Some(groups) = thread_groups.iter().find(|&&groups| groups > MAX_THREAD_GROUPS) {
                return Err(error(format!("{groups} groups are too many")));
            }
            let bound: Vec<_> = queue.bound.drain(..).map(|buffer| buffer.map(|buffer| buffer.get())).collect();
            for (binding, buffer) in shader.bindings.iter().zip(&bound) {
                let is_rw = binding.binding_type == EBindingType::RWBuffer && buffer.is_some();
                if is_rw && bound.iter().filter(|&other| other == buffer).count() > 1 {
                    return Err(error(format!("the buffer of {} is also bound to another name", binding.name)));
                }
            }
            queue.commands.push(Command::Dispatch(shader, bound, thread_groups));
            Ok(())
        });
    }

    fn schedule_readback(&mut self, dst: &Arc<dyn ComputeBuffer>, src: &Arc<dyn ComputeBuffer>) {
        self.record(|queue| {
            let (dst, src) = (queue.own_buffer(dst)?, queue.own_buffer(src)?);
            let (to, from) = (dst.get(), src.get());
            if dst.buffer_type != EBufferType::ReadbackBuffer || to.size() != from.size() {
                return Err(error("the destination is not a read-back buffer of the source"));
            }
            if !queue.readbacks.iter().any(|other| Arc::ptr_eq(other, &dst)) {
                queue.readbacks.push(dst);
            }
            queue.commands.push(Command::Copy(from, to));
            Ok(())
        });
    }

    fn execute(&mut self) -> Result<(), ComputeError> {
        self.shader = None;
        self.bound.clear();
        let commands = std::mem::take(&mut self.commands);
        let readbacks = std::mem::take(&mut self.readbacks);
        if let Some(error) = self.error.take() {
            return Err(error);
        }
        self.wait()?;
        let submission =
            checked(&self.gpu.device, || self.gpu.queue.submit([self.encode(&commands)])).map_err(error)?;
        // The error scopes do not get the loss of the device, but then the index is wrong
        let poll_type = PollType::Wait { submission_index: Some(submission.clone()), timeout: Some(Duration::ZERO) };
        match poll_device(&self.gpu.device, poll_type).map_err(ComputeError::Device)? {
            Ok(_) | Err(PollError::Timeout) => {}
            Err(e) => return Err(ComputeError::Device(e.to_string())),
        }
        let (sender, finished) = mpsc::channel();
        let mapped = checked(&self.gpu.device, || {
            for buffer in &readbacks {
                let sender = sender.clone();
                // An error shows when the words are read
                buffer.get().map_async(wgpu::MapMode::Read, .., move |_| sender.send(()).unwrap_or(()));
            }
            self.gpu.queue.on_submitted_work_done(move || sender.send(()).unwrap_or(()));
        });
        let missing = readbacks.len() + 1;
        self.executing = Some(Executing { submission, finished, missing, readbacks });
        mapped.map_err(ComputeError::Device)
    }

    fn try_wait(&mut self) -> Result<bool, ComputeError> {
        self.poll(false)
    }

    fn wait(&mut self) -> Result<(), ComputeError> {
        self.poll(true).map(|_| ())
    }
}
