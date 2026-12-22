// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::rtti;

unported_shape!(EmptyShape, Empty, Empty, EmptyShapeSettings(base));

/// Creates a shape without volume that collides with nothing.
#[derive(Clone, Default)]
pub struct EmptyShapeSettings {
    /// The base class of C++.
    pub base: ShapeSettingsBase,
    /// The center of mass.
    pub center_of_mass: Vec3,
}

rtti!(EmptyShapeSettings, "EmptyShapeSettings": dyn ShapeSettings { ..base, "mCenterOfMass": center_of_mass });

impl EmptyShapeSettings {
    /// The settings. The center of mass is 0 by default in C++.
    pub fn new(center_of_mass: Vec3) -> Self {
        Self { base: ShapeSettingsBase::default(), center_of_mass }
    }
}

impl EmptyShape {
    /// An empty shape. The center of mass is 0 by default in C++.
    pub fn new(_: Vec3) -> Result<Self, ShapeError> {
        Err(NOT_PORTED)
    }

    pub(crate) fn register(_: &mut CollisionDispatch) {}
}
