// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::bits::binary_enum32;
use crate::*;
use rustyjolt_math::{Quat, Vec3};
use rustyjolt_stream::{StreamIn, enum_attribute, rtti};
use std::io::{Result, Write};
use std::sync::Arc;

/// How a path limits the rotation of body 2.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EPathRotationConstraintType {
    /// It does not.
    #[default]
    Free,
    /// Only a rotation around the tangent of the path is possible.
    ConstrainAroundTangent,
    /// Only a rotation around the normal of the path is possible.
    ConstrainAroundNormal,
    /// Only a rotation around the binormal of the path is possible.
    ConstrainAroundBinormal,
    /// Body 2 follows the rotation of the path.
    ConstrainToPath,
    /// Body 2 keeps its rotation relative to body 1.
    FullyConstrained,
}

binary_enum32!(EPathRotationConstraintType {
    Free,
    ConstrainAroundTangent,
    ConstrainAroundNormal,
    ConstrainAroundBinormal,
    ConstrainToPath,
    FullyConstrained
});
enum_attribute!(EPathRotationConstraintType {
    Free,
    ConstrainAroundTangent,
    ConstrainAroundNormal,
    ConstrainAroundBinormal,
    ConstrainToPath,
    FullyConstrained
});

/// Settings of a [`PathConstraint`]. Body 1 has the path and body 2 moves along it.
#[derive(Clone)]
pub struct PathConstraintSettings {
    /// The base class of C++.
    pub base: TwoBodyConstraintSettingsBase,
    /// The path, relative to body 1. The constraint does nothing without one.
    pub path: Option<Arc<dyn PathConstraintPath>>,
    /// The position of the start of the path relative to the origin of body 1.
    pub path_position: Vec3,
    /// The rotation of the start of the path relative to body 1.
    pub path_rotation: Quat,
    /// The place on the path where body 2 is at the start.
    pub path_fraction: f32,
    /// The maximum force of the friction without a motor (unit: N).
    pub max_friction_force: f32,
    /// The motor along the path.
    pub position_motor_settings: MotorSettings,
    /// How the path limits the rotation.
    pub rotation_constraint_type: EPathRotationConstraintType,
}

rtti!(PathConstraintSettings, "PathConstraintSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base,
    "mPath": path,
    "mPathPosition": path_position,
    "mPathRotation": path_rotation,
    "mPathFraction": path_fraction,
    "mMaxFrictionForce": max_friction_force,
    "mPositionMotorSettings": position_motor_settings,
    "mRotationConstraintType": rotation_constraint_type,
});

impl ConstraintSettings for PathConstraintSettings {
    fn base(&self) -> &ConstraintSettingsBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ConstraintSettingsBase {
        &mut self.base.base
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        todo!()
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        todo!()
    }
}

impl TwoBodyConstraintSettings for PathConstraintSettings {
    fn create(&self, body1: BodyRef, body2: BodyRef) -> Box<dyn TwoBodyConstraint> {
        Box::new(PathConstraint::new(body1, body2, self))
    }

    fn clone_settings(&self) -> Arc<dyn TwoBodyConstraintSettings> {
        Arc::new(self.clone())
    }
}

impl Default for PathConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            path: None,
            path_position: Vec3::zero(),
            path_rotation: Quat::identity(),
            path_fraction: 0.0,
            max_friction_force: 0.0,
            position_motor_settings: MotorSettings::default(),
            rotation_constraint_type: EPathRotationConstraintType::Free,
        }
    }
}
