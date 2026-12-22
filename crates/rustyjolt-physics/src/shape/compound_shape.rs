// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::{Quat, Vec3};
use rustyjolt_stream::rtti;

/// A child in the settings of a compound shape.
#[derive(Clone)]
pub struct SubShapeSettings {
    /// The shape.
    pub shape: ShapeSource,
    /// The position.
    pub position: Vec3,
    /// The rotation.
    pub rotation: Quat,
    /// For the application. Not the same as [`ShapeSettingsBase::user_data`].
    pub user_data: u32,
}

rtti!(SubShapeSettings, "CompoundShapeSettings::SubShapeSettings" {
    "mShape": shape.settings, "mPosition": position, "mRotation": rotation, "mUserData": user_data
});

impl Default for SubShapeSettings {
    fn default() -> Self {
        Self { shape: ShapeSource::default(), position: Vec3::zero(), rotation: Quat::identity(), user_data: 0 }
    }
}

/// The values that all settings of compound shapes have.
#[derive(Clone, Default)]
pub struct CompoundShapeSettings {
    /// The base class of C++.
    pub base: ShapeSettingsBase,
    /// The children.
    pub sub_shapes: Vec<SubShapeSettings>,
}

rtti!(CompoundShapeSettings, "CompoundShapeSettings" { ..base, "mSubShapes": sub_shapes });

impl CompoundShapeSettings {
    /// Adds a child. The user data is 0 by default in C++.
    pub fn add_shape(&mut self, position: Vec3, rotation: Quat, shape: impl Into<ShapeSource>, user_data: u32) {
        self.sub_shapes.push(SubShapeSettings { shape: shape.into(), position, rotation, user_data });
    }
}

/// The functions of `CompoundShape` that need no value of the class.
pub(crate) struct CompoundShape;

impl CompoundShape {
    pub(crate) fn register(_: &mut CollisionDispatch) {}
}
