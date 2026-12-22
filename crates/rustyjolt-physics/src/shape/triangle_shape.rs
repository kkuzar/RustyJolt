// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::rtti;

unported_shape!(TriangleShape, Convex, Triangle, TriangleShapeSettings(base.base));
unported_support!(TriangleNoConvex, TriangleWithConvex);

/// Creates one triangle.
#[derive(Clone, Default)]
pub struct TriangleShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// The first vertex.
    pub v1: Vec3,
    /// The second vertex.
    pub v2: Vec3,
    /// The third vertex.
    pub v3: Vec3,
    /// The convex radius. The triangle grows with it.
    pub convex_radius: f32,
}

rtti!(TriangleShapeSettings, "TriangleShapeSettings": dyn ShapeSettings {
    ..base, "mV1": v1, "mV2": v2, "mV3": v3, "mConvexRadius": convex_radius
});

impl TriangleShapeSettings {
    /// The settings with the default density. The convex radius is 0 by default in C++.
    pub fn new(v1: Vec3, v2: Vec3, v3: Vec3, convex_radius: f32, material: Option<PhysicsMaterialRef>) -> Self {
        Self { base: ConvexShapeSettings { material, ..Default::default() }, v1, v2, v3, convex_radius }
    }
}

impl TriangleShape {
    /// A triangle with the default density. The convex radius is 0 by default in C++.
    pub fn new(_: Vec3, _: Vec3, _: Vec3, _: f32, _: Option<PhysicsMaterialRef>) -> Result<Self, ShapeError> {
        Err(NOT_PORTED)
    }

    pub(crate) fn register(_: &mut CollisionDispatch) {}
}
