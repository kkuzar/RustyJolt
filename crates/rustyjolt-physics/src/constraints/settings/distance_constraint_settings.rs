// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::constraint_settings;
use crate::*;
use rustyjolt_math::RVec3;
use rustyjolt_stream::rtti;

/// Settings of a [`DistanceConstraint`].
#[derive(Clone, Debug)]
pub struct DistanceConstraintSettings {
    /// The base class of C++.
    pub base: TwoBodyConstraintSettingsBase,
    /// The space of the positions and axes.
    pub space: EConstraintSpace,
    /// The position on body 1.
    pub point1: RVec3,
    /// The position on body 2.
    pub point2: RVec3,
    /// The minimum distance. In world space a negative value is replaced by the distance of the two points.
    pub min_distance: f32,
    /// The maximum distance, as `min_distance`.
    pub max_distance: f32,
    /// Makes the limits soft.
    pub limits_spring_settings: SpringSettings,
}

rtti!(DistanceConstraintSettings, "DistanceConstraintSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base,
    "mSpace": space,
    "mPoint1": point1,
    "mPoint2": point2,
    "mMinDistance": min_distance,
    "mMaxDistance": max_distance,
    "mSpringMode": limits_spring_settings.mode,
    "mFrequency": limits_spring_settings.frequency,
    "mDamping": limits_spring_settings.damping,
});
constraint_settings!(DistanceConstraintSettings => DistanceConstraint {
    space,
    point1,
    point2,
    min_distance,
    max_distance,
    limits_spring_settings,
});

impl Default for DistanceConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            space: EConstraintSpace::WorldSpace,
            point1: RVec3::zero(),
            point2: RVec3::zero(),
            min_distance: -1.0,
            max_distance: -1.0,
            limits_spring_settings: SpringSettings::default(),
        }
    }
}
