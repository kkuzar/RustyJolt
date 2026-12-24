// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Skeletons, their animation and the mapping between two of them.

#[cfg(feature = "debug-renderer")]
mod draw;
mod skeletal_animation;
#[allow(clippy::module_inception)]
mod skeleton;
mod skeleton_mapper;
mod skeleton_pose;

#[cfg(feature = "debug-renderer")]
pub use draw::*;
pub use {skeletal_animation::*, skeleton::*, skeleton_mapper::*, skeleton_pose::*};
