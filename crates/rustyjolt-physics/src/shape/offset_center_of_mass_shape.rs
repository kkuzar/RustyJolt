// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::rtti;

unported_shape!(OffsetCenterOfMassShape, Decorated, OffsetCenterOfMass, OffsetCenterOfMassShapeSettings(base.base));

/// Creates a shape with another center of mass.
#[derive(Clone, Default)]
pub struct OffsetCenterOfMassShapeSettings {
    /// The base class of C++.
    pub base: DecoratedShapeSettings,
    /// How far the center of mass moves.
    pub offset: Vec3,
}

rtti!(OffsetCenterOfMassShapeSettings, "OffsetCenterOfMassShapeSettings": dyn ShapeSettings {
    ..base, "mOffset": offset
});

impl OffsetCenterOfMassShapeSettings {
    /// The settings.
    pub fn new(offset: Vec3, inner: impl Into<ShapeSource>) -> Self {
        Self { base: DecoratedShapeSettings::new(inner), offset }
    }
}

impl OffsetCenterOfMassShape {
    /// The shape. An error when `inner` has too many shapes in shapes.
    pub fn new(_: Shape, _: Vec3) -> Result<Self, ShapeError> {
        Err(NOT_PORTED)
    }

    pub(crate) fn register(_: &mut CollisionDispatch) {}
}
