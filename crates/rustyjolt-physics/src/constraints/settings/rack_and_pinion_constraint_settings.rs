// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::constraint_settings;
use crate::*;
use rustyjolt_math::{JPH_PI, Vec3};
use rustyjolt_stream::rtti;

/// Settings of a [`RackAndPinionConstraint`]. Body 1 is the pinion (the gear) and body 2 the rack (the slider).
#[derive(Clone, Debug)]
pub struct RackAndPinionConstraintSettings {
    /// The base class of C++.
    pub base: TwoBodyConstraintSettingsBase,
    /// The space of the positions and axes.
    pub space: EConstraintSpace,
    /// The axis of the rotation of the pinion.
    pub hinge_axis: Vec3,
    /// The axis of the movement of the rack.
    pub slider_axis: Vec3,
    /// The ratio of the movements: `rotation of the pinion = ratio * translation of the rack`.
    pub ratio: f32,
}

rtti!(RackAndPinionConstraintSettings, "RackAndPinionConstraintSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base,
    "mSpace": space,
    "mHingeAxis": hinge_axis,
    "mSliderAxis": slider_axis,
    "mRatio": ratio,
});
constraint_settings!(RackAndPinionConstraintSettings => RackAndPinionConstraint {
    space,
    hinge_axis,
    slider_axis,
    ratio,
});

impl Default for RackAndPinionConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            space: EConstraintSpace::WorldSpace,
            hinge_axis: Vec3::axis_x(),
            slider_axis: Vec3::axis_x(),
            ratio: 1.0,
        }
    }
}

impl RackAndPinionConstraintSettings {
    /// Calculates the ratio from the numbers of teeth and the length of the rack.
    pub fn set_ratio(&mut self, num_teeth_rack: i32, rack_length: f32, num_teeth_pinion: i32) {
        self.ratio = 2.0 * JPH_PI * num_teeth_rack as f32 / (rack_length * num_teeth_pinion as f32);
    }
}
