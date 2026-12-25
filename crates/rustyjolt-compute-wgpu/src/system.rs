// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `ComputeSystemWGPU` and `ComputeShaderWGPU`

use crate::buffer::ComputeBufferWGPU;
use crate::queue::ComputeQueueWGPU;
use crate::{Gpu, checked};
use rustyjolt_compute::cpu::EBindingType;
use rustyjolt_compute::{ComputeBuffer, ComputeError, ComputeQueue, ComputeShader, ComputeSystem, EBufferType};
use std::any::Any;
use std::borrow::Cow;
use std::collections::BTreeMap;
use std::sync::Arc;
use wgpu::naga::{AddressSpace, StorageAccess, front::wgsl, proc::Layouter};

macro_rules! shaders {
    ($($name:literal)*) => { [$(($name, include_str!(concat!("../shaders/", $name, ".wgsl")))),*] };
}

/// All shaders of Jolt.
const SHADERS: [(&str, &str); 17] = shaders! {
    "HairApplyDeltaTransform" "HairApplyGlobalPose" "HairCalculateCollisionPlanes" "HairCalculateRenderPositions"
    "HairGridAccumulate" "HairGridClear" "HairGridNormalize" "HairIntegrate" "HairSkinRoots" "HairSkinVertices"
    "HairTeleport" "HairUpdateRoots" "HairUpdateStrands" "HairUpdateVelocity" "HairUpdateVelocityIntegrate"
    "TestCompute" "TestCompute2"
};

/// Runs shaders on a device of wgpu.
pub struct ComputeSystemWGPU {
    gpu: Arc<Gpu>,
    shaders: BTreeMap<String, Cow<'static, str>>,
}

impl ComputeSystemWGPU {
    /// Uses the device of the application, and its queue. Buffers and shaders of another system are an error, also when it
    /// has the same device. The hair needs `max_storage_buffers_per_shader_stage` of 13 or more, but the
    /// default of wgpu is 8: ask for the limits of the adapter. Large hair also needs large buffers.
    pub fn new(device: wgpu::Device, queue: wgpu::Queue) -> Self {
        let shaders = SHADERS.map(|(name, source)| (name.into(), source.into())).into();
        Self { gpu: Arc::new(Gpu { device, queue }), shaders }
    }

    /// Creates a device with all limits of the adapter. C++: `CreateComputeSystem`.
    pub fn create(backends: wgpu::Backends) -> Result<Self, ComputeError> {
        let not_available = |error: String| ComputeError::NotAvailable(error);
        let descriptor =
            wgpu::InstanceDescriptor { backends, ..wgpu::InstanceDescriptor::new_without_display_handle() };
        let adapter = pollster::block_on(wgpu::Instance::new(descriptor).request_adapter(&Default::default()))
            .map_err(|e| not_available(e.to_string()))?;
        let descriptor = wgpu::DeviceDescriptor { required_limits: adapter.limits(), ..Default::default() };
        let (device, queue) =
            pollster::block_on(adapter.request_device(&descriptor)).map_err(|e| not_available(e.to_string()))?;
        Ok(Self::new(device, queue))
    }

    /// Makes a shader known. It replaces a shader with the same name, also one of the hair. `wgsl` is a file as `slangc`
    /// writes it: the function is `main`, and all buffers are in group 0 and have the names of the HLSL source.
    /// The function must use each buffer that the file declares, otherwise a dispatch is an error.
    pub fn register_shader(&mut self, name: &str, wgsl: &str) {
        self.shaders.insert(name.into(), Cow::Owned(wgsl.into()));
    }

    /// The device.
    pub fn get_device(&self) -> &wgpu::Device {
        &self.gpu.device
    }

    /// The memory of a buffer of this backend, for example to render it. [`ComputeBuffer::write_words`] replaces it.
    pub fn get_buffer(buffer: &dyn ComputeBuffer) -> Option<wgpu::Buffer> {
        let any: &dyn Any = buffer;
        any.downcast_ref().map(ComputeBufferWGPU::get)
    }
}

/// A variable of the shader.
pub(crate) struct Binding {
    pub(crate) name: String,
    pub(crate) binding_type: EBindingType,
    pub(crate) index: u32,
    /// The smallest buffer in bytes, which has one element.
    pub(crate) size: u32,
}

pub(crate) struct ComputeShaderWGPU {
    pub(crate) gpu: Arc<Gpu>,
    pub(crate) name: String,
    pub(crate) pipeline: wgpu::ComputePipeline,
    pub(crate) bindings: Vec<Binding>,
    pub(crate) group_size: [u32; 3],
}

impl ComputeShader for ComputeShaderWGPU {
    fn get_group_size(&self) -> [u32; 3] {
        self.group_size
    }
}

/// The variables and the group size of a shader.
fn parse(source: &str) -> Result<(Vec<Binding>, [u32; 3]), String> {
    let module = wgsl::parse_str(source).map_err(|e| e.emit_to_string(source))?;
    let main = module.entry_points.iter().find(|e| e.name == "main").ok_or("there is no function main")?;
    let mut layouter = Layouter::default();
    layouter.update(module.to_ctx()).map_err(|e| e.to_string())?;
    let mut bindings = Vec::new();
    for (_, variable) in module.global_variables.iter() {
        let Some(binding) = variable.binding else { continue };
        let name = variable.name.as_deref().unwrap_or_default();
        let binding_type = match variable.space {
            AddressSpace::Uniform => EBindingType::ConstantBuffer,
            AddressSpace::Storage { access } if access.contains(StorageAccess::STORE) => EBindingType::RWBuffer,
            AddressSpace::Storage { .. } => EBindingType::Buffer,
            _ => return Err(format!("{name} is not a buffer")),
        };
        // Slang adds `_mData_<number>` to a buffer of `float3`
        let name = name.split("_mData").next().unwrap_or_default().into();
        bindings.push(Binding { name, binding_type, index: binding.binding, size: layouter[variable.ty].size });
    }
    Ok((bindings, main.workgroup_size))
}

impl ComputeSystem for ComputeSystemWGPU {
    fn create_compute_shader(&self, name: &str, group_size: [u32; 3]) -> Result<Arc<dyn ComputeShader>, ComputeError> {
        let error = |text: String| ComputeError::Shader(format!("{name}: {text}"));
        let source = self.shaders.get(name).ok_or_else(|| error("not registered".into()))?;
        let (bindings, size) = parse(source).map_err(error)?;
        if size != group_size {
            return Err(error(format!("the group size is {size:?}, not {group_size:?}")));
        }
        let pipeline = checked(&self.gpu.device, || {
            let source = wgpu::ShaderSource::Wgsl(Cow::Borrowed(source));
            let module =
                self.gpu.device.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some(name), source });
            self.gpu.device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(name),
                layout: None,
                module: &module,
                entry_point: Some("main"),
                compilation_options: Default::default(),
                cache: None,
            })
        });
        let pipeline = pipeline.map_err(error)?;
        let (gpu, name) = (self.gpu.clone(), name.into());
        Ok(Arc::new(ComputeShaderWGPU { gpu, name, pipeline, bindings, group_size }))
    }

    fn create_compute_buffer(
        &self,
        buffer_type: EBufferType,
        size: usize,
        stride: usize,
        data: Option<&[u32]>,
    ) -> Result<Arc<dyn ComputeBuffer>, ComputeError> {
        Ok(Arc::new(ComputeBufferWGPU::new(self.gpu.clone(), buffer_type, size, stride, data)?))
    }

    fn create_compute_queue(&self) -> Result<Box<dyn ComputeQueue>, ComputeError> {
        Ok(Box::new(ComputeQueueWGPU::new(self.gpu.clone())))
    }
}
