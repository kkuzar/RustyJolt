// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Skeletons, their animation and the mapping between two of them.

mod skeletal_animation;
#[allow(clippy::module_inception)]
mod skeleton;
mod skeleton_mapper;
mod skeleton_pose;

// Empty until their package is merged. Remove the attribute then
#[allow(unused_imports)]
pub use {skeletal_animation::*, skeleton::*, skeleton_mapper::*, skeleton_pose::*};
