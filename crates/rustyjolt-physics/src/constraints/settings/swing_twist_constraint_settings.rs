// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::constraint_settings;
use crate::bits::binary_enum;
use crate::*;
use rustyjolt_math::{RVec3, Vec3};
use rustyjolt_stream::{enum_attribute, rtti};

/// The shape of the limits of a swing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ESwingType {
    /// A cone. The limits are symmetric.
    #[default]
    Cone,
    /// A pyramid. The limits can be asymmetric.
    Pyramid,
}

binary_enum!(ESwingType { Cone, Pyramid });
enum_attribute!(ESwingType { Cone, Pyramid });

/// Settings of a [`SwingTwistConstraint`].
#[derive(Clone, Debug)]
pub struct SwingTwistConstraintSettings {
    /// The base class of C++.
    pub base: TwoBodyConstraintSettingsBase,
    /// The space of the positions and axes.
    pub space: EConstraintSpace,
    /// The position on body 1.
    pub position1: RVec3,
    /// The twist axis on body 1.
    pub twist_axis1: Vec3,
    /// The plane axis on body 1, perpendicular to `twist_axis1`.
    pub plane_axis1: Vec3,
    /// The position on body 2.
    pub position2: RVec3,
    /// The twist axis on body 2.
    pub twist_axis2: Vec3,
    /// The plane axis on body 2, perpendicular to `twist_axis2`.
    pub plane_axis2: Vec3,
    /// The shape of the limits of the swing.
    pub swing_type: ESwingType,
    /// The limit of the swing around the normal axis (unit: rad).
    pub normal_half_cone_angle: f32,
    /// The limit of the swing around the plane axis (unit: rad).
    pub plane_half_cone_angle: f32,
    /// The minimum twist, from -π to π.
    pub twist_min_angle: f32,
    /// The maximum twist, from -π to π.
    pub twist_max_angle: f32,
    /// The maximum torque of the friction without a motor (unit: N m).
    pub max_friction_torque: f32,
    /// The motor of the swing.
    pub swing_motor_settings: MotorSettings,
    /// The motor of the twist.
    pub twist_motor_settings: MotorSettings,
}

rtti!(SwingTwistConstraintSettings, "SwingTwistConstraintSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base,
    "mSpace": space,
    "mPosition1": position1,
    "mTwistAxis1": twist_axis1,
    "mPlaneAxis1": plane_axis1,
    "mPosition2": position2,
    "mTwistAxis2": twist_axis2,
    "mPlaneAxis2": plane_axis2,
    "mSwingType": swing_type,
    "mNormalHalfConeAngle": normal_half_cone_angle,
    "mPlaneHalfConeAngle": plane_half_cone_angle,
    "mTwistMinAngle": twist_min_angle,
    "mTwistMaxAngle": twist_max_angle,
    "mMaxFrictionTorque": max_friction_torque,
    "mSwingMotorSettings": swing_motor_settings,
    "mTwistMotorSettings": twist_motor_settings,
});
constraint_settings!(SwingTwistConstraintSettings => SwingTwistConstraint {
    space,
    position1,
    twist_axis1,
    plane_axis1,
    position2,
    twist_axis2,
    plane_axis2,
    swing_type,
    normal_half_cone_angle,
    plane_half_cone_angle,
    twist_min_angle,
    twist_max_angle,
    max_friction_torque,
    swing_motor_settings,
    twist_motor_settings,
});

impl Default for SwingTwistConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            space: EConstraintSpace::WorldSpace,
            position1: RVec3::zero(),
            twist_axis1: Vec3::axis_x(),
            plane_axis1: Vec3::axis_y(),
            position2: RVec3::zero(),
            twist_axis2: Vec3::axis_x(),
            plane_axis2: Vec3::axis_y(),
            swing_type: ESwingType::Cone,
            normal_half_cone_angle: 0.0,
            plane_half_cone_angle: 0.0,
            twist_min_angle: 0.0,
            twist_max_angle: 0.0,
            max_friction_torque: 0.0,
            swing_motor_settings: MotorSettings::default(),
            twist_motor_settings: MotorSettings::default(),
        }
    }
}
