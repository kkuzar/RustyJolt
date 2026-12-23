// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The backend that runs shaders on the CPU, in the thread that calls `dispatch`. A shader is a Rust function, see
//! [`cpu_shader!`](crate::cpu_shader).

mod buffer;
mod queue;
mod shader;
mod system;

pub use shader::{Binding, CpuShader, EBindingType, Slot, Slots, Threads};
pub use system::ComputeSystemCPU;
