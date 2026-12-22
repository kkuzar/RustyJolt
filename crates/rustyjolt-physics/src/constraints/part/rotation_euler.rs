// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_stream::StreamIn;
use std::io::{Result, Write};

/// Removes the 3 degrees of freedom of the rotation, with Euler angles.
#[derive(Clone, Debug, Default)]
pub struct RotationEulerConstraintPart {}

impl RotationEulerConstraintPart {
    /// The inverse of the present rotation from body 1 to body 2.
    pub fn get_inv_initial_orientation(body1: BodyRef, body2: BodyRef) -> Quat {
        todo!()
    }

    /// The inverse of the rotation from body 1 to body 2 where the axes X and Y of both are equal.
    pub fn get_inv_initial_orientation_xy(axis_x1: Vec3, axis_y1: Vec3, axis_x2: Vec3, axis_y2: Vec3) -> Quat {
        todo!()
    }

    /// The same for the axes X and Z.
    pub fn get_inv_initial_orientation_xz(axis_x1: Vec3, axis_z1: Vec3, axis_x2: Vec3, axis_z2: Vec3) -> Quat {
        todo!()
    }

    /// Calculates what does not change in the velocity phase.
    pub fn calculate_constraint_properties(&mut self, bodies: &[BodyStep; 2], rotation1: Mat44, rotation2: Mat44) {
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
        inv_initial_orientation: Quat,
        baumgarte: f32,
    ) -> bool {
        todo!()
    }

    /// The impulse of the last step, for the direction of the constraint.
    pub fn get_total_lambda(&self) -> Vec3 {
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
