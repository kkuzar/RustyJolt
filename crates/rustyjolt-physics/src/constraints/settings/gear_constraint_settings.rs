// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::constraint_settings;
use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::rtti;

/// Settings of a [`GearConstraint`].
#[derive(Clone, Debug)]
pub struct GearConstraintSettings {
    /// The base class of C++.
    pub base: TwoBodyConstraintSettingsBase,
    /// The space of the positions and axes.
    pub space: EConstraintSpace,
    /// The axis of the rotation on body 1.
    pub hinge_axis1: Vec3,
    /// The axis of the rotation on body 2.
    pub hinge_axis2: Vec3,
    /// The ratio of the rotations: `rotation1 = -ratio * rotation2`.
    pub ratio: f32,
}

rtti!(GearConstraintSettings, "GearConstraintSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base,
    "mSpace": space,
    "mHingeAxis1": hinge_axis1,
    "mHingeAxis2": hinge_axis2,
    "mRatio": ratio,
});
constraint_settings!(GearConstraintSettings => GearConstraint {
    space,
    hinge_axis1,
    hinge_axis2,
    ratio,
});

impl Default for GearConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            space: EConstraintSpace::WorldSpace,
            hinge_axis1: Vec3::axis_x(),
            hinge_axis2: Vec3::axis_x(),
            ratio: 1.0,
        }
    }
}

impl GearConstraintSettings {
    /// Calculates the ratio from the number of teeth of both gears.
    pub fn set_ratio(&mut self, num_teeth_gear1: i32, num_teeth_gear2: i32) {
        self.ratio = num_teeth_gear2 as f32 / num_teeth_gear1 as f32;
    }
}
