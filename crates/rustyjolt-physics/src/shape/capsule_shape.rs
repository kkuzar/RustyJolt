// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;
use rustyjolt_stream::rtti;

unported_shape!(CapsuleShape, Convex, Capsule, CapsuleShapeSettings(base.base));
unported_support!(CapsuleNoConvex, CapsuleWithConvex);

/// Creates a capsule: a cylinder along Y with half spheres at its ends.
#[derive(Clone, Default)]
pub struct CapsuleShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// The radius.
    pub radius: f32,
    /// Half of the height without the half spheres. 0 creates a [`SphereShape`].
    pub half_height_of_cylinder: f32,
}

rtti!(CapsuleShapeSettings, "CapsuleShapeSettings": dyn ShapeSettings {
    ..base, "mRadius": radius, "mHalfHeightOfCylinder": half_height_of_cylinder
});

impl CapsuleShapeSettings {
    /// The settings with the default density. `half_height` is without the half spheres.
    pub fn new(half_height: f32, radius: f32, material: Option<PhysicsMaterialRef>) -> Self {
        Self {
            base: ConvexShapeSettings { material, ..Default::default() },
            half_height_of_cylinder: half_height,
            radius,
        }
    }
}

impl CapsuleShape {
    /// A capsule with the default density. `half_height` is without the half spheres and more than 0.
    pub fn new(_: f32, _: f32, _: Option<PhysicsMaterialRef>) -> Result<Self, ShapeError> {
        Err(NOT_PORTED)
    }
}
