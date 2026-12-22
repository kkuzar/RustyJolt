// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::*;
use crate::*;
use rustyjolt_stream::rtti;

unported_shape!(TaperedCapsuleShape, Convex, TaperedCapsule, TaperedCapsuleShapeSettings(base.base));
unported_support!(TaperedCapsuleSupport);

/// Creates a capsule with two radii.
#[derive(Clone, Default)]
pub struct TaperedCapsuleShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// Half of the distance between the centers of the spheres.
    pub half_height_of_tapered_cylinder: f32,
    /// The radius of the sphere at the top.
    pub top_radius: f32,
    /// The radius of the sphere at the bottom.
    pub bottom_radius: f32,
}

rtti!(TaperedCapsuleShapeSettings, "TaperedCapsuleShapeSettings": dyn ShapeSettings {
    ..base, "mHalfHeightOfTaperedCylinder": half_height_of_tapered_cylinder, "mTopRadius": top_radius, "mBottomRadius": bottom_radius
});

impl TaperedCapsuleShapeSettings {
    /// The settings with the default density.
    pub fn new(half_height: f32, top_radius: f32, bottom_radius: f32, material: Option<PhysicsMaterialRef>) -> Self {
        Self {
            base: ConvexShapeSettings { material, ..Default::default() },
            half_height_of_tapered_cylinder: half_height,
            top_radius,
            bottom_radius,
        }
    }
}
