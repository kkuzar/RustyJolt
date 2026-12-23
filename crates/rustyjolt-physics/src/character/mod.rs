// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Characters.

#[allow(clippy::module_inception)]
mod character;
mod character_base;
mod character_id;
mod character_virtual;
mod character_vs_character;

pub use character_base::*;
pub use character_id::*;
pub use character_virtual::*;
pub use character_vs_character::*;

// Empty until its package is merged. Remove the attribute then
#[allow(unused_imports)]
pub use character::*;
