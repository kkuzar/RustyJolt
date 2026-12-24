// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Hair: strands of rods that follow a head, on the CPU or on the GPU.
//!
//! ```no_run
//! # use rustyjolt_compute::{ComputeSystem, cpu::ComputeSystemCPU};
//! # use rustyjolt_math::{Mat44, Quat, RVec3};
//! # use rustyjolt_physics::{ObjectLayer, PhysicsSystem, hair::*};
//! # use std::sync::Arc;
//! # fn f(
//! #     vertices: &[SVertex], strands: &[SStrand], physics: &PhysicsSystem, layer: ObjectLayer,
//! # ) -> Result<(), Box<dyn std::error::Error>> {
//! let mut system = ComputeSystemCPU::default();
//! hair_register_shaders(&mut system); // Only for the CPU
//! let shaders = HairShaders::new(&system)?;
//! let mut queue = system.create_compute_queue()?;
//!
//! // The groom, which many hairs can share
//! let mut settings = HairSettings { materials: vec![Material::default()], ..Default::default() };
//! settings.init_render_and_simulation_strands(vertices, strands)?;
//! settings.init()?;
//! let groom = Arc::new(settings).init_compute(&system)?;
//!
//! // One head
//! let mut hair = Hair::new(groom, RVec3::zero(), Quat::identity(), layer);
//! hair.init(&system)?;
//! hair.update(1.0 / 60.0, Mat44::identity(), None, physics, &shaders, &system, &mut *queue)?;
//! queue.execute_and_wait()?;
//! # Ok(())
//! # }
//! ```

mod buffers;
mod collision_buffers;
mod context;
#[cfg(feature = "debug-renderer")]
mod draw;
#[allow(clippy::module_inception)] // The names of Jolt
mod hair;
mod init;
mod read_back;
mod settings;
pub mod shaders;
mod skin;
mod strands;
mod streams;
mod structs;
mod validate;

pub use buffers::HairBuffers;
#[cfg(feature = "debug-renderer")]
pub use draw::{ERenderStrandColor, HairDrawSettings};
pub use hair::{Hair, RenderPositionsToFloat3};
pub use settings::*;
pub use shaders::{HairShaders, hair_register_shaders};
pub use structs::*;

use rustyjolt_compute::ComputeError;
use std::borrow::Cow;
use std::fmt::{Display, Formatter};

/// Why hair cannot be made or updated.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum HairError {
    /// The settings or the arguments of a function are wrong.
    Invalid(Cow<'static, str>),
    /// The compute system failed.
    Compute(ComputeError),
}

impl Display for HairError {
    fn fmt(&self, f: &mut Formatter) -> std::fmt::Result {
        match self {
            Self::Invalid(text) => f.write_str(text),
            Self::Compute(error) => error.fmt(f),
        }
    }
}

impl std::error::Error for HairError {}

impl From<ComputeError> for HairError {
    fn from(error: ComputeError) -> Self {
        Self::Compute(error)
    }
}
