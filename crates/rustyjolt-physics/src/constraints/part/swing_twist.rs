// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use rustyjolt_math::Quat;
use rustyjolt_stream::StreamIn;
use std::io::{Result, Write};

/// Limits the swing and the twist of a rotation. X is the twist axis.
#[derive(Clone, Debug, Default)]
pub struct SwingTwistConstraintPart {}

impl SwingTwistConstraintPart {
    /// A bit of [`clamp_swing_twist`](Self::clamp_swing_twist).
    pub const CLAMPED_TWIST_MIN: u32 = 1 << 0;
    /// A bit of [`clamp_swing_twist`](Self::clamp_swing_twist).
    pub const CLAMPED_TWIST_MAX: u32 = 1 << 1;
    /// A bit of [`clamp_swing_twist`](Self::clamp_swing_twist).
    pub const CLAMPED_SWING_Y_MIN: u32 = 1 << 2;
    /// A bit of [`clamp_swing_twist`](Self::clamp_swing_twist).
    pub const CLAMPED_SWING_Y_MAX: u32 = 1 << 3;
    /// A bit of [`clamp_swing_twist`](Self::clamp_swing_twist).
    pub const CLAMPED_SWING_Z_MIN: u32 = 1 << 4;
    /// A bit of [`clamp_swing_twist`](Self::clamp_swing_twist).
    pub const CLAMPED_SWING_Z_MAX: u32 = 1 << 5;

    /// Sets the shape of the limits of the swing.
    pub fn set_swing_type(&mut self, swing_type: ESwingType) {
        todo!()
    }

    /// The shape of the limits of the swing.
    pub fn get_swing_type(&self) -> ESwingType {
        todo!()
    }

    /// Sets the limits (unit: rad).
    pub fn set_limits(
        &mut self,
        twist_min_angle: f32,
        twist_max_angle: f32,
        swing_y_min_angle: f32,
        swing_y_max_angle: f32,
        swing_z_min_angle: f32,
        swing_z_max_angle: f32,
    ) {
        todo!()
    }

    /// Moves the rotation into the limits. Returns the `CLAMPED` bits of the limits that it was outside of.
    pub fn clamp_swing_twist(&self, swing: &mut Quat, twist: &mut Quat) -> u32 {
        todo!()
    }

    /// Calculates what does not change in the velocity phase. `constraint_rotation` is the rotation of the constraint in
    /// the space of the constraint.
    pub fn calculate_constraint_properties(
        &mut self,
        bodies: &[BodyStep; 2],
        constraint_rotation: Quat,
        constraint_to_world: Quat,
    ) {
        todo!()
    }

    /// Forgets the impulse and does nothing until the properties are calculated again.
    pub fn deactivate(&mut self) {
        todo!()
    }

    /// If the constraint part does something.
    pub fn is_active(&self) -> bool {
        todo!()
    }

    /// Applies the impulse of the last step.
    pub fn warm_start(&mut self, velocities: &mut VelocityPair, warm_start_impulse_ratio: f32) {
        todo!()
    }

    /// One iteration for the velocities. Returns true when an impulse was applied.
    pub fn solve_velocity_constraint(&mut self, velocities: &mut VelocityPair) -> bool {
        todo!()
    }

    /// One iteration for the positions. Returns true when a body was moved.
    pub fn solve_position_constraint(
        &self,
        bodies: &[BodyStep; 2],
        constraint_rotation: Quat,
        constraint_to_body1: Quat,
        constraint_to_body2: Quat,
        baumgarte: f32,
    ) -> bool {
        todo!()
    }

    /// The impulse of the last step for the swing around Y.
    pub fn get_total_swing_y_lambda(&self) -> f32 {
        todo!()
    }

    /// The impulse of the last step for the swing around Z.
    pub fn get_total_swing_z_lambda(&self) -> f32 {
        todo!()
    }

    /// The impulse of the last step for the twist.
    pub fn get_total_twist_lambda(&self) -> f32 {
        todo!()
    }

    /// Saves the impulse.
    pub fn save_state(&self, stream: &mut dyn Write) -> Result<()> {
        todo!()
    }

    /// Restores what [`save_state`](Self::save_state) saved.
    pub fn restore_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        todo!()
    }
}
