// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::constraint_settings;
use crate::*;
use rustyjolt_math::{RVec3, Vec3};
use rustyjolt_stream::rtti;

/// Settings of a [`SliderConstraint`].
#[derive(Clone, Debug)]
pub struct SliderConstraintSettings {
    /// The base class of C++.
    pub base: TwoBodyConstraintSettingsBase,
    /// The space of the positions and axes.
    pub space: EConstraintSpace,
    /// In world space: calculate `point1` and `point2` from the positions of the bodies, so that the present position is 0.
    pub auto_detect_point: bool,
    /// The position on body 1. The position of the slider is 0 where the two points are equal.
    pub point1: RVec3,
    /// The axis of the movement on body 1.
    pub slider_axis1: Vec3,
    /// Perpendicular to `slider_axis1`.
    pub normal_axis1: Vec3,
    /// The position on body 2.
    pub point2: RVec3,
    /// The axis of the movement on body 2.
    pub slider_axis2: Vec3,
    /// Perpendicular to `slider_axis2`.
    pub normal_axis2: Vec3,
    /// The minimum position, at most 0.
    pub limits_min: f32,
    /// The maximum position, at least 0.
    pub limits_max: f32,
    /// Makes the limits soft.
    pub limits_spring_settings: SpringSettings,
    /// The maximum force of the friction without a motor (unit: N).
    pub max_friction_force: f32,
    /// The motor along the slider axis.
    pub motor_settings: MotorSettings,
}

rtti!(SliderConstraintSettings, "SliderConstraintSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base,
    "mSpace": space,
    "mAutoDetectPoint": auto_detect_point,
    "mPoint1": point1,
    "mSliderAxis1": slider_axis1,
    "mNormalAxis1": normal_axis1,
    "mPoint2": point2,
    "mSliderAxis2": slider_axis2,
    "mNormalAxis2": normal_axis2,
    "mLimitsMin": limits_min,
    "mLimitsMax": limits_max,
    "mSpringMode": limits_spring_settings.mode,
    "mFrequency": limits_spring_settings.frequency,
    "mDamping": limits_spring_settings.damping,
    "mMaxFrictionForce": max_friction_force,
    "mMotorSettings": motor_settings,
});
constraint_settings!(SliderConstraintSettings => SliderConstraint {
    space,
    auto_detect_point,
    point1,
    slider_axis1,
    normal_axis1,
    point2,
    slider_axis2,
    normal_axis2,
    limits_min,
    limits_max,
    max_friction_force,
    limits_spring_settings,
    motor_settings,
});

impl Default for SliderConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            space: EConstraintSpace::WorldSpace,
            auto_detect_point: false,
            point1: RVec3::zero(),
            slider_axis1: Vec3::axis_x(),
            normal_axis1: Vec3::axis_y(),
            point2: RVec3::zero(),
            slider_axis2: Vec3::axis_x(),
            normal_axis2: Vec3::axis_y(),
            limits_min: -f32::MAX,
            limits_max: f32::MAX,
            limits_spring_settings: SpringSettings::default(),
            max_friction_force: 0.0,
            motor_settings: MotorSettings::default(),
        }
    }
}

impl SliderConstraintSettings {
    /// Sets both slider axes and calculates the normal axes. The space must be the world space.
    pub fn set_slider_axis(&mut self, slider_axis: Vec3) {
        debug_assert_eq!(self.space, EConstraintSpace::WorldSpace);
        (self.slider_axis1, self.slider_axis2) = (slider_axis, slider_axis);
        self.normal_axis1 = slider_axis.get_normalized_perpendicular();
        self.normal_axis2 = self.normal_axis1;
    }
}
