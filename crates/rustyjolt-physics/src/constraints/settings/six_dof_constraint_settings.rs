// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::constraint_settings;
use crate::*;
use rustyjolt_math::{RVec3, Vec3};
use rustyjolt_stream::rtti;

/// An axis of a [`SixDOFConstraint`], also an index. C++ calls it `SixDOFConstraintSettings::EAxis`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum EAxis {
    TranslationX,
    TranslationY,
    TranslationZ,
    RotationX,
    RotationY,
    RotationZ,
}

impl EAxis {
    /// The number of axes.
    pub const NUM: usize = 6;

    /// The number of axes for the translation, which are the first.
    pub const NUM_TRANSLATION: usize = 3;

    /// All axes.
    pub const ALL: [Self; Self::NUM] =
        [Self::TranslationX, Self::TranslationY, Self::TranslationZ, Self::RotationX, Self::RotationY, Self::RotationZ];
}

/// Settings of a [`SixDOFConstraint`]. The arrays have one value for each [`EAxis`].
#[derive(Clone, Debug)]
pub struct SixDOFConstraintSettings {
    /// The base class of C++.
    pub base: TwoBodyConstraintSettingsBase,
    /// The space of the positions and axes.
    pub space: EConstraintSpace,
    /// The position on body 1.
    pub position1: RVec3,
    /// The X axis on body 1.
    pub axis_x1: Vec3,
    /// The Y axis on body 1.
    pub axis_y1: Vec3,
    /// The position on body 2.
    pub position2: RVec3,
    /// The X axis on body 2.
    pub axis_x2: Vec3,
    /// The Y axis on body 2.
    pub axis_y2: Vec3,
    /// The maximum force (unit: N) or torque (unit: N m) of the friction.
    pub max_friction: [f32; EAxis::NUM],
    /// The shape of the limits of the swing.
    pub swing_type: ESwingType,
    /// The minimum position (unit: m) or angle (unit: rad), 0 where the frames of both bodies are equal.
    ///
    /// The angles are from -π to π. With a cone, Y and Z must be symmetric: only the maximum counts, from 0 to π. See
    /// [`make_free_axis`](Self::make_free_axis) and [`make_fixed_axis`](Self::make_fixed_axis) for an axis without limits.
    pub limit_min: [f32; EAxis::NUM],
    /// The maximum, as `limit_min`.
    pub limit_max: [f32; EAxis::NUM],
    /// Makes the limits of the translation soft. Those of the rotation are always hard.
    pub limits_spring_settings: [SpringSettings; EAxis::NUM_TRANSLATION],
    /// The motors.
    pub motor_settings: [MotorSettings; EAxis::NUM],
}

rtti!(SixDOFConstraintSettings, "SixDOFConstraintSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base,
    "mSpace": space,
    "mPosition1": position1,
    "mAxisX1": axis_x1,
    "mAxisY1": axis_y1,
    "mPosition2": position2,
    "mAxisX2": axis_x2,
    "mAxisY2": axis_y2,
    "mMaxFriction": max_friction,
    "mSwingType": swing_type,
    "mLimitMin": limit_min,
    "mLimitMax": limit_max,
    "mLimitsSpringSettings": limits_spring_settings,
    "mMotorSettings": motor_settings,
});
constraint_settings!(SixDOFConstraintSettings => SixDOFConstraint {
    space,
    position1,
    axis_x1,
    axis_y1,
    position2,
    axis_x2,
    axis_y2,
    max_friction,
    swing_type,
    limit_min,
    limit_max,
    limits_spring_settings,
    motor_settings,
});

impl Default for SixDOFConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            space: EConstraintSpace::WorldSpace,
            position1: RVec3::zero(),
            axis_x1: Vec3::axis_x(),
            axis_y1: Vec3::axis_y(),
            position2: RVec3::zero(),
            axis_x2: Vec3::axis_x(),
            axis_y2: Vec3::axis_y(),
            max_friction: [0.0; EAxis::NUM],
            swing_type: ESwingType::Cone,
            limit_min: [-f32::MAX; EAxis::NUM],
            limit_max: [f32::MAX; EAxis::NUM],
            limits_spring_settings: Default::default(),
            motor_settings: Default::default(),
        }
    }
}

impl SixDOFConstraintSettings {
    /// Makes an axis free.
    pub fn make_free_axis(&mut self, axis: EAxis) {
        self.set_limited_axis(axis, -f32::MAX, f32::MAX);
    }

    /// If an axis is free.
    pub fn is_free_axis(&self, axis: EAxis) -> bool {
        self.limit_min[axis as usize] == -f32::MAX && self.limit_max[axis as usize] == f32::MAX
    }

    /// Fixes an axis at 0.
    pub fn make_fixed_axis(&mut self, axis: EAxis) {
        self.set_limited_axis(axis, f32::MAX, -f32::MAX);
    }

    /// If an axis is fixed.
    pub fn is_fixed_axis(&self, axis: EAxis) -> bool {
        self.limit_min[axis as usize] >= self.limit_max[axis as usize]
    }

    /// Sets the limits of an axis. It is fixed when `max < min`.
    pub fn set_limited_axis(&mut self, axis: EAxis, min: f32, max: f32) {
        (self.limit_min[axis as usize], self.limit_max[axis as usize]) = (min, max);
    }
}
