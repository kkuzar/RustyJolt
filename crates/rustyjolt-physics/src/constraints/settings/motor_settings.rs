// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::bits::binary_enum32;
use crate::{ESpringMode, SpringSettings};
use rustyjolt_stream::{binary_state, rtti};

/// What a motor does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EMotorState {
    /// Nothing.
    #[default]
    Off,
    /// Drives to the target velocity. Only the limits of the force or torque limit it.
    Velocity,
    /// Drives to the target position with `stiffness * (target_position - position) - damping * velocity`.
    Position,
    /// Drives to both with `stiffness * (target_position - position) + damping * (target_velocity - velocity)`.
    PositionAndVelocity,
}

binary_enum32!(EMotorState { Off, Velocity, Position, PositionAndVelocity });

impl EMotorState {
    /// If the motor has a target velocity. C++ calls it `IsVelocityMotor`.
    pub fn is_velocity_motor(self) -> bool {
        matches!(self, Self::Velocity | Self::PositionAndVelocity)
    }

    /// If the motor has a target position. C++ calls it `IsPositionMotor`.
    pub fn is_position_motor(self) -> bool {
        matches!(self, Self::Position | Self::PositionAndVelocity)
    }
}

/// The motor of a constraint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorSettings {
    /// Drives to the target position. A motor for only the velocity does not use it.
    pub spring_settings: SpringSettings,
    /// The minimum force of a linear motor (unit: N), usually `-max_force_limit`.
    pub min_force_limit: f32,
    /// The maximum force of a linear motor (unit: N).
    pub max_force_limit: f32,
    /// The minimum torque of an angular motor (unit: N m), usually `-max_torque_limit`.
    pub min_torque_limit: f32,
    /// The maximum torque of an angular motor (unit: N m).
    pub max_torque_limit: f32,
}

binary_state!(MotorSettings { spring_settings, min_force_limit, max_force_limit, min_torque_limit, max_torque_limit });
rtti!(MotorSettings, "MotorSettings" {
    "mSpringMode": spring_settings.mode,
    "mFrequency": spring_settings.frequency,
    "mDamping": spring_settings.damping,
    "mMinForceLimit": min_force_limit,
    "mMaxForceLimit": max_force_limit,
    "mMinTorqueLimit": min_torque_limit,
    "mMaxTorqueLimit": max_torque_limit,
});

impl Default for MotorSettings {
    fn default() -> Self {
        Self::new(ESpringMode::FrequencyAndDamping, 2.0, 1.0)
    }
}

impl MotorSettings {
    /// A motor without limits.
    pub fn new(mode: ESpringMode, frequency_or_stiffness: f32, damping: f32) -> Self {
        Self::with_limits(mode, frequency_or_stiffness, damping, f32::MAX, f32::MAX)
    }

    /// A motor with symmetric limits.
    pub fn with_limits(
        mode: ESpringMode,
        frequency_or_stiffness: f32,
        damping: f32,
        force_limit: f32,
        torque_limit: f32,
    ) -> Self {
        let settings = Self {
            spring_settings: SpringSettings::new(mode, frequency_or_stiffness, damping),
            min_force_limit: -force_limit,
            max_force_limit: force_limit,
            min_torque_limit: -torque_limit,
            max_torque_limit: torque_limit,
        };
        debug_assert!(settings.is_valid());
        settings
    }

    /// Sets asymmetric limits of the force.
    pub fn set_force_limits(&mut self, min: f32, max: f32) {
        debug_assert!(min <= max);
        (self.min_force_limit, self.max_force_limit) = (min, max);
    }

    /// Sets asymmetric limits of the torque.
    pub fn set_torque_limits(&mut self, min: f32, max: f32) {
        debug_assert!(min <= max);
        (self.min_torque_limit, self.max_torque_limit) = (min, max);
    }

    /// Sets symmetric limits of the force.
    pub fn set_force_limit(&mut self, limit: f32) {
        (self.min_force_limit, self.max_force_limit) = (-limit, limit);
    }

    /// Sets symmetric limits of the torque.
    pub fn set_torque_limit(&mut self, limit: f32) {
        (self.min_torque_limit, self.max_torque_limit) = (-limit, limit);
    }

    /// If the spring is not negative and each minimum is at most the maximum.
    pub fn is_valid(&self) -> bool {
        self.spring_settings.frequency >= 0.0
            && self.spring_settings.damping >= 0.0
            && self.min_force_limit <= self.max_force_limit
            && self.min_torque_limit <= self.max_torque_limit
    }
}
