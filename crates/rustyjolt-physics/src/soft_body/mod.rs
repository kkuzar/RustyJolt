// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Soft bodies: particles that constraints keep together.

mod create_constraints;
mod creation_settings;
mod optimize;
mod rods;
mod settings_stream;
mod shared_settings;
mod skinned_normals;
mod validate;

pub use creation_settings::*;
pub use settings_stream::*;
pub use shared_settings::*;
