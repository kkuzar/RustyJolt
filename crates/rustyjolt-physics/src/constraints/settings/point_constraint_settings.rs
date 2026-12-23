// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::constraint_settings;
use crate::*;
use rustyjolt_math::RVec3;
use rustyjolt_stream::rtti;

/// Settings of a [`PointConstraint`].
#[derive(Clone, Debug)]
pub struct PointConstraintSettings {
    /// The base class of C++.
    pub base: TwoBodyConstraintSettingsBase,
    /// The space of the positions and axes.
    pub space: EConstraintSpace,
    /// The position on body 1.
    pub point1: RVec3,
    /// The position on body 2, in world space usually the same as `point1`.
    pub point2: RVec3,
}

rtti!(PointConstraintSettings, "PointConstraintSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base,
    "mSpace": space,
    "mPoint1": point1,
    "mPoint2": point2,
});
constraint_settings!(PointConstraintSettings => PointConstraint {
    space,
    point1,
    point2,
});

impl Default for PointConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            space: EConstraintSpace::WorldSpace,
            point1: RVec3::zero(),
            point2: RVec3::zero(),
        }
    }
}
