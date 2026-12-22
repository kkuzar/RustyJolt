// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::Color;
use rustyjolt_stream::{BinaryState, SerializableObject, StreamIn, binary_state, rtti};
use std::io::{Result, Write};
use std::sync::{Arc, OnceLock};

/// The surface of a shape or of a part of it. The user implements it, for example to choose a sound for a contact.
///
/// `rustyjolt_stream::save_object` and `restore_object::<dyn PhysicsMaterial>` are `SaveBinaryState` and
/// `sRestoreFromBinaryState` of C++.
pub trait PhysicsMaterial: SerializableObject + BinaryState {
    /// The name, for debugging.
    fn get_debug_name(&self) -> &str {
        "Unknown"
    }

    /// The color, for debugging.
    fn get_debug_color(&self) -> Color {
        Color::GREY
    }
}

rtti!(dyn PhysicsMaterial, "PhysicsMaterial");

static DEFAULT: OnceLock<Arc<dyn PhysicsMaterial>> = OnceLock::new();

/// The material of shapes without materials. C++ calls it `PhysicsMaterial::sDefault`.
pub fn default_physics_material() -> &'static Arc<dyn PhysicsMaterial> {
    DEFAULT.get_or_init(|| Arc::new(PhysicsMaterialSimple { debug_name: "Default".into(), ..Default::default() }))
}

/// Replaces the default material. This is possible once, before its first use; after that it returns the material.
pub fn set_default_physics_material(
    material: Arc<dyn PhysicsMaterial>,
) -> std::result::Result<(), Arc<dyn PhysicsMaterial>> {
    DEFAULT.set(material)
}

/// An object of the class `PhysicsMaterial` itself, which is not abstract in C++.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PhysicsMaterialBase;

impl PhysicsMaterial for PhysicsMaterialBase {}
rtti!(PhysicsMaterialBase, "PhysicsMaterial": dyn PhysicsMaterial);

impl BinaryState for PhysicsMaterialBase {
    fn save_binary_state(&self, _: &mut dyn Write) -> Result<()> {
        Ok(())
    }

    fn restore_binary_state(&mut self, _: &mut StreamIn) -> Result<()> {
        Ok(())
    }
}

/// A material with a name and a color.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PhysicsMaterialSimple {
    /// The name.
    pub debug_name: String,
    /// The color.
    pub debug_color: Color,
}

impl Default for PhysicsMaterialSimple {
    fn default() -> Self {
        Self { debug_name: String::new(), debug_color: Color::GREY }
    }
}

impl PhysicsMaterial for PhysicsMaterialSimple {
    fn get_debug_name(&self) -> &str {
        &self.debug_name
    }

    fn get_debug_color(&self) -> Color {
        self.debug_color
    }
}

binary_state!(PhysicsMaterialSimple { debug_name, debug_color });
rtti!(PhysicsMaterialSimple, "PhysicsMaterialSimple": dyn PhysicsMaterial {
    "mDebugName": debug_name, "mDebugColor": debug_color
});
