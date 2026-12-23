// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Ragdolls.

#[allow(clippy::module_inception)]
mod ragdoll;
mod ragdoll_settings;
mod stabilize;

// Empty until their package is merged. Remove the attribute then
#[allow(unused_imports)]
pub use {ragdoll::*, ragdoll_settings::*, stabilize::*};
