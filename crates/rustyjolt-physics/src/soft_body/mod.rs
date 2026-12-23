// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Soft bodies: particles that constraints keep together.

#[cfg(all(test, not(loom)))]
mod body_tests;
mod collision_response;
mod contact_listener;
mod create_constraints;
mod creation_settings;
#[cfg(feature = "debug-renderer")]
mod draw;
mod find_collisions;
mod layout;
mod manifold;
mod motion_properties;
mod optimize;
mod positions;
mod rods;
mod settings_stream;
mod shared_settings;
mod skinned_normals;
mod skinning;
mod soft_body_shape;
mod soft_body_vertex;
mod solver;
mod update;
mod validate;

pub use contact_listener::*;
pub use creation_settings::*;
#[cfg(feature = "debug-renderer")]
pub use draw::ESoftBodyConstraintColor;
pub(crate) use find_collisions::*;
pub use manifold::*;
pub use motion_properties::*;
pub use settings_stream::*;
pub use shared_settings::*;
pub use soft_body_shape::*;
pub use soft_body_vertex::*;
pub(crate) use update::*;
