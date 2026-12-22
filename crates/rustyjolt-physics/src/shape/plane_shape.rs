// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;
use rustyjolt_geometry::Plane;
use rustyjolt_stream::rtti;

unported_shape!(PlaneShape, Plane, Plane, PlaneShapeSettings(base));

/// Creates a half space: everything below a plane. Only static bodies can have it.
#[derive(Clone)]
pub struct PlaneShapeSettings {
    /// The base class of C++.
    pub base: ShapeSettingsBase,
    /// The plane. Its normal points away from the half space.
    pub plane: Plane,
    /// The material, `None` for the default one.
    pub material: Option<PhysicsMaterialRef>,
    /// The bounding box ends at this distance from the origin, and collisions outside of it can be missed.
    pub half_extent: f32,
}

rtti!(PlaneShapeSettings, "PlaneShapeSettings": dyn ShapeSettings {
    ..base, "mPlane": plane, "mMaterial": material, "mHalfExtent": half_extent
});

impl Default for PlaneShapeSettings {
    fn default() -> Self {
        Self::new(Plane::default(), None, PlaneShape::DEFAULT_HALF_EXTENT)
    }
}

impl PlaneShapeSettings {
    /// The settings. The half extent is [`PlaneShape::DEFAULT_HALF_EXTENT`] by default in C++.
    pub fn new(plane: Plane, material: Option<PhysicsMaterialRef>, half_extent: f32) -> Self {
        Self { base: ShapeSettingsBase::default(), plane, material, half_extent }
    }
}

impl PlaneShape {
    /// The default of C++ for [`PlaneShapeSettings::half_extent`]. C++ calls it `cDefaultHalfExtent`.
    pub const DEFAULT_HALF_EXTENT: f32 = 1000.0;

    /// A plane. The half extent is [`Self::DEFAULT_HALF_EXTENT`] by default in C++.
    pub fn new(_: Plane, _: Option<PhysicsMaterialRef>, _: f32) -> Result<Self, ShapeError> {
        Err(NOT_PORTED)
    }

    pub(crate) fn register(_: &mut CollisionDispatch) {}
}
