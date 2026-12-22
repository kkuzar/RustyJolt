// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `PhysicsMaterialSimple.h`, until the crate with the materials exists: a class with a base class.

use rustyjolt_math::Color;
use rustyjolt_stream::{BinaryState, SerializableObject, binary_state, rtti};

/// The base class.
pub trait PhysicsMaterial: SerializableObject + BinaryState {}

pub struct PhysicsMaterialSimple {
    pub debug_name: String,
    pub debug_color: Color,
}

impl Default for PhysicsMaterialSimple {
    fn default() -> Self {
        Self { debug_name: String::new(), debug_color: Color::GREY }
    }
}

impl PhysicsMaterial for PhysicsMaterialSimple {}
binary_state!(PhysicsMaterialSimple { debug_name, debug_color });
rtti!(PhysicsMaterialSimple, "PhysicsMaterialSimple": dyn PhysicsMaterial);
