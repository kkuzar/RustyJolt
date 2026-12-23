// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::constraint_settings;
use crate::*;
use rustyjolt_math::RVec3;
use rustyjolt_stream::rtti;

/// Settings of a [`PulleyConstraint`].
///
/// The constraint keeps `length1 + ratio * length2` between the minimum and the maximum. A length is the distance of a point
/// on the body from a fixed point.
#[derive(Clone, Debug)]
pub struct PulleyConstraintSettings {
    /// The base class of C++.
    pub base: TwoBodyConstraintSettingsBase,
    /// The space of the positions and axes.
    pub space: EConstraintSpace,
    /// The position on body 1.
    pub body_point1: RVec3,
    /// The fixed point for body 1, always in world space.
    pub fixed_point1: RVec3,
    /// The position on body 2.
    pub body_point2: RVec3,
    /// The fixed point for body 2, always in world space.
    pub fixed_point2: RVec3,
    /// The factor for the second length, for a block and tackle.
    pub ratio: f32,
    /// The minimum length; -1 is the length at the creation.
    pub min_length: f32,
    /// The maximum length; -1 is the length at the creation.
    pub max_length: f32,
}

rtti!(PulleyConstraintSettings, "PulleyConstraintSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base,
    "mSpace": space,
    "mBodyPoint1": body_point1,
    "mFixedPoint1": fixed_point1,
    "mBodyPoint2": body_point2,
    "mFixedPoint2": fixed_point2,
    "mRatio": ratio,
    "mMinLength": min_length,
    "mMaxLength": max_length,
});
constraint_settings!(PulleyConstraintSettings => PulleyConstraint {
    space,
    body_point1,
    fixed_point1,
    body_point2,
    fixed_point2,
    ratio,
    min_length,
    max_length,
});

impl Default for PulleyConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            space: EConstraintSpace::WorldSpace,
            body_point1: RVec3::zero(),
            fixed_point1: RVec3::zero(),
            body_point2: RVec3::zero(),
            fixed_point2: RVec3::zero(),
            ratio: 1.0,
            min_length: 0.0,
            max_length: -1.0,
        }
    }
}
