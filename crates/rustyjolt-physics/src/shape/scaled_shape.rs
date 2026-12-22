// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::rtti;

unported_shape!(ScaledShape, Decorated, Scaled, ScaledShapeSettings(base.base));

/// Creates a shape with a scale.
#[derive(Clone)]
pub struct ScaledShapeSettings {
    /// The base class of C++.
    pub base: DecoratedShapeSettings,
    /// The scale, in the local space of the inner shape.
    pub scale: Vec3,
}

rtti!(ScaledShapeSettings, "ScaledShapeSettings": dyn ShapeSettings {
    ..base, "mScale": scale
});

impl Default for ScaledShapeSettings {
    fn default() -> Self {
        Self { base: DecoratedShapeSettings::default(), scale: Vec3::one() }
    }
}

impl ScaledShapeSettings {
    /// The settings.
    pub fn new(inner: impl Into<ShapeSource>, scale: Vec3) -> Self {
        Self { base: DecoratedShapeSettings::new(inner), scale }
    }
}

impl ScaledShape {
    /// The shape. An error when `inner` has too many shapes in shapes.
    pub fn new(_: Shape, _: Vec3) -> Result<Self, ShapeError> {
        Err(NOT_PORTED)
    }

    pub(crate) fn register(_: &mut CollisionDispatch) {}
}
