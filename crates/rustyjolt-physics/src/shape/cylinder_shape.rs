// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;
use rustyjolt_stream::rtti;

unported_shape!(CylinderShape, Convex, Cylinder, CylinderShapeSettings(base.base));
unported_support!(CylinderSupport);

/// Creates a cylinder along Y.
#[derive(Clone, Default)]
pub struct CylinderShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// Half of the height.
    pub half_height: f32,
    /// The radius.
    pub radius: f32,
    /// The convex radius. The cylinder does not grow with it.
    pub convex_radius: f32,
}

rtti!(CylinderShapeSettings, "CylinderShapeSettings": dyn ShapeSettings {
    ..base, "mHalfHeight": half_height, "mRadius": radius, "mConvexRadius": convex_radius
});

impl CylinderShapeSettings {
    /// The settings with the default density. The convex radius is [`DEFAULT_CONVEX_RADIUS`] by default in C++.
    pub fn new(half_height: f32, radius: f32, convex_radius: f32, material: Option<PhysicsMaterialRef>) -> Self {
        Self { base: ConvexShapeSettings { material, ..Default::default() }, half_height, radius, convex_radius }
    }
}

impl CylinderShape {
    /// A cylinder with the default density. The convex radius is [`DEFAULT_CONVEX_RADIUS`] by default in C++.
    pub fn new(_: f32, _: f32, _: f32, _: Option<PhysicsMaterialRef>) -> Result<Self, ShapeError> {
        Err(NOT_PORTED)
    }
}
