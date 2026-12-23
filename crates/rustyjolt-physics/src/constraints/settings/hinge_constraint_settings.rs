// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::constraint_settings;
use crate::*;
use rustyjolt_math::{JPH_PI, RVec3, Vec3};
use rustyjolt_stream::rtti;

/// Settings of a [`HingeConstraint`].
#[derive(Clone, Debug)]
pub struct HingeConstraintSettings {
    /// The base class of C++.
    pub base: TwoBodyConstraintSettingsBase,
    /// The space of the positions and axes.
    pub space: EConstraintSpace,
    /// The position on body 1.
    pub point1: RVec3,
    /// The axis of the rotation on body 1.
    pub hinge_axis1: Vec3,
    /// Perpendicular to `hinge_axis1`. The angle is 0 where the two normal axes are equal in world space.
    pub normal_axis1: Vec3,
    /// The position on body 2.
    pub point2: RVec3,
    /// The axis of the rotation on body 2.
    pub hinge_axis2: Vec3,
    /// Perpendicular to `hinge_axis2`.
    pub normal_axis2: Vec3,
    /// The minimum angle, from -π to 0.
    pub limits_min: f32,
    /// The maximum angle, from 0 to π.
    pub limits_max: f32,
    /// Makes the limits soft.
    pub limits_spring_settings: SpringSettings,
    /// The maximum torque of the friction without a motor (unit: N m).
    pub max_friction_torque: f32,
    /// The motor around the hinge axis.
    pub motor_settings: MotorSettings,
}

rtti!(HingeConstraintSettings, "HingeConstraintSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base,
    "mSpace": space,
    "mPoint1": point1,
    "mHingeAxis1": hinge_axis1,
    "mNormalAxis1": normal_axis1,
    "mPoint2": point2,
    "mHingeAxis2": hinge_axis2,
    "mNormalAxis2": normal_axis2,
    "mLimitsMin": limits_min,
    "mLimitsMax": limits_max,
    "mLimitsSpringSettings": limits_spring_settings,
    "mMaxFrictionTorque": max_friction_torque,
    "mMotorSettings": motor_settings,
});
constraint_settings!(HingeConstraintSettings => HingeConstraint {
    space,
    point1,
    hinge_axis1,
    normal_axis1,
    point2,
    hinge_axis2,
    normal_axis2,
    limits_min,
    limits_max,
    max_friction_torque,
    limits_spring_settings,
    motor_settings,
});

impl Default for HingeConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            space: EConstraintSpace::WorldSpace,
            point1: RVec3::zero(),
            hinge_axis1: Vec3::axis_y(),
            normal_axis1: Vec3::axis_x(),
            point2: RVec3::zero(),
            hinge_axis2: Vec3::axis_y(),
            normal_axis2: Vec3::axis_x(),
            limits_min: -JPH_PI,
            limits_max: JPH_PI,
            limits_spring_settings: SpringSettings::default(),
            max_friction_torque: 0.0,
            motor_settings: MotorSettings::default(),
        }
    }
}
