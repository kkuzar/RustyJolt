// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::constraint_settings;
use crate::*;
use rustyjolt_math::{RVec3, Vec3};
use rustyjolt_stream::rtti;

/// Settings of a [`FixedConstraint`].
#[derive(Clone, Debug)]
pub struct FixedConstraintSettings {
    /// The base class of C++.
    pub base: TwoBodyConstraintSettingsBase,
    /// The space of the positions and axes.
    pub space: EConstraintSpace,
    /// In world space: calculate `point1` and `point2` from the positions of the bodies, which keep their relative position
    /// and rotation.
    pub auto_detect_point: bool,
    /// The position on body 1.
    pub point1: RVec3,
    /// The X axis on body 1.
    pub axis_x1: Vec3,
    /// The Y axis on body 1.
    pub axis_y1: Vec3,
    /// The position on body 2.
    pub point2: RVec3,
    /// The X axis on body 2.
    pub axis_x2: Vec3,
    /// The Y axis on body 2.
    pub axis_y2: Vec3,
}

rtti!(FixedConstraintSettings, "FixedConstraintSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base,
    "mSpace": space,
    "mAutoDetectPoint": auto_detect_point,
    "mPoint1": point1,
    "mAxisX1": axis_x1,
    "mAxisY1": axis_y1,
    "mPoint2": point2,
    "mAxisX2": axis_x2,
    "mAxisY2": axis_y2,
});
constraint_settings!(FixedConstraintSettings => FixedConstraint {
    space,
    auto_detect_point,
    point1,
    axis_x1,
    axis_y1,
    point2,
    axis_x2,
    axis_y2,
});

impl Default for FixedConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            space: EConstraintSpace::WorldSpace,
            auto_detect_point: false,
            point1: RVec3::zero(),
            axis_x1: Vec3::axis_x(),
            axis_y1: Vec3::axis_y(),
            point2: RVec3::zero(),
            axis_x2: Vec3::axis_x(),
            axis_y2: Vec3::axis_y(),
        }
    }
}
