// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;
use rustyjolt_stream::rtti;

unported_shape!(TaperedCylinderShape, Convex, TaperedCylinder, TaperedCylinderShapeSettings(base.base));
unported_support!(TaperedCylinderSupport);
unported_triangles!(TaperedCylinderTriangles);

/// Creates a cylinder with two radii.
#[derive(Clone, Default)]
pub struct TaperedCylinderShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// Half of the height.
    pub half_height: f32,
    /// The radius at the top.
    pub top_radius: f32,
    /// The radius at the bottom.
    pub bottom_radius: f32,
    /// The convex radius. The shape does not grow with it.
    pub convex_radius: f32,
}

rtti!(TaperedCylinderShapeSettings, "TaperedCylinderShapeSettings": dyn ShapeSettings {
    ..base, "mHalfHeight": half_height, "mTopRadius": top_radius, "mBottomRadius": bottom_radius, "mConvexRadius": convex_radius
});

impl TaperedCylinderShapeSettings {
    /// The settings with the default density. The convex radius is [`DEFAULT_CONVEX_RADIUS`] by default in C++.
    pub fn new(
        half_height: f32,
        top_radius: f32,
        bottom_radius: f32,
        convex_radius: f32,
        material: Option<PhysicsMaterialRef>,
    ) -> Self {
        Self {
            base: ConvexShapeSettings { material, ..Default::default() },
            half_height,
            top_radius,
            bottom_radius,
            convex_radius,
        }
    }
}
