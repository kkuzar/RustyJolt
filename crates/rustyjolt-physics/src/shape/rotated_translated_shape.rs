// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;
use rustyjolt_math::{Quat, Vec3};
use rustyjolt_stream::rtti;

unported_shape!(RotatedTranslatedShape, Decorated, RotatedTranslated, RotatedTranslatedShapeSettings(base.base));

/// Creates a shape that is rotated and moved.
#[derive(Clone)]
pub struct RotatedTranslatedShapeSettings {
    /// The base class of C++.
    pub base: DecoratedShapeSettings,
    /// The position of the inner shape.
    pub position: Vec3,
    /// The rotation of the inner shape.
    pub rotation: Quat,
}

rtti!(RotatedTranslatedShapeSettings, "RotatedTranslatedShapeSettings": dyn ShapeSettings {
    ..base, "mPosition": position, "mRotation": rotation
});

impl Default for RotatedTranslatedShapeSettings {
    fn default() -> Self {
        Self { base: DecoratedShapeSettings::default(), position: Vec3::zero(), rotation: Quat::identity() }
    }
}

impl RotatedTranslatedShapeSettings {
    /// The settings.
    pub fn new(position: Vec3, rotation: Quat, inner: impl Into<ShapeSource>) -> Self {
        Self { base: DecoratedShapeSettings::new(inner), position, rotation }
    }
}

impl RotatedTranslatedShape {
    /// The shape. An error when `inner` has too many shapes in shapes.
    pub fn new(_: Vec3, _: Quat, _: Shape) -> Result<Self, ShapeError> {
        Err(NOT_PORTED)
    }

    pub(crate) fn register(_: &mut CollisionDispatch) {}
}
