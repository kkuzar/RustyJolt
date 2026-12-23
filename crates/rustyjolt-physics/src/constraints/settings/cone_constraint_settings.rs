// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::constraint_settings;
use crate::*;
use rustyjolt_math::{RVec3, Vec3};
use rustyjolt_stream::rtti;

/// Settings of a [`ConeConstraint`].
#[derive(Clone, Debug)]
pub struct ConeConstraintSettings {
    /// The base class of C++.
    pub base: TwoBodyConstraintSettingsBase,
    /// The space of the positions and axes.
    pub space: EConstraintSpace,
    /// The position on body 1.
    pub point1: RVec3,
    /// The twist axis on body 1.
    pub twist_axis1: Vec3,
    /// The position on body 2.
    pub point2: RVec3,
    /// The twist axis on body 2.
    pub twist_axis2: Vec3,
    /// Half of the maximum angle between the two twist axes.
    pub half_cone_angle: f32,
}

rtti!(ConeConstraintSettings, "ConeConstraintSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base,
    "mSpace": space,
    "mPoint1": point1,
    "mTwistAxis1": twist_axis1,
    "mPoint2": point2,
    "mTwistAxis2": twist_axis2,
    "mHalfConeAngle": half_cone_angle,
});
constraint_settings!(ConeConstraintSettings => ConeConstraint {
    space,
    point1,
    twist_axis1,
    point2,
    twist_axis2,
    half_cone_angle,
});

impl Default for ConeConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            space: EConstraintSpace::WorldSpace,
            point1: RVec3::zero(),
            twist_axis1: Vec3::axis_x(),
            point2: RVec3::zero(),
            twist_axis2: Vec3::axis_x(),
            half_cone_angle: 0.0,
        }
    }
}
