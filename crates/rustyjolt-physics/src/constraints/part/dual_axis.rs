// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use rustyjolt_math::{Mat44, Vec3, Vector};
use rustyjolt_stream::StreamIn;
use std::io::{Result, Write};

/// Removes 2 degrees of freedom of the translation, so that only a movement perpendicular to `n1` and `n2` is possible.
#[derive(Clone, Debug, Default)]
pub struct DualAxisConstraintPart {}

impl DualAxisConstraintPart {
    /// Calculates what does not change in the velocity phase.
    pub fn calculate_constraint_properties(
        &mut self,
        bodies: &[BodyStep; 2],
        rotation1: Mat44,
        r1_plus_u: Vec3,
        rotation2: Mat44,
        r2: Vec3,
        n1: Vec3,
        n2: Vec3,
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
    pub fn warm_start(&mut self, velocities: &mut VelocityPair, n1: Vec3, n2: Vec3, warm_start_impulse_ratio: f32) {
        todo!()
    }

    /// One iteration for the velocities. Returns true when an impulse was applied.
    pub fn solve_velocity_constraint(&mut self, velocities: &mut VelocityPair, n1: Vec3, n2: Vec3) -> bool {
        todo!()
    }

    /// One iteration for the positions. Returns true when a body was moved.
    pub fn solve_position_constraint(
        &self,
        bodies: &[BodyStep; 2],
        u: Vec3,
        n1: Vec3,
        n2: Vec3,
        baumgarte: f32,
    ) -> bool {
        todo!()
    }

    /// Changes the impulse for the next warm start.
    pub fn set_total_lambda(&mut self, lambda: Vector<2>) {
        todo!()
    }

    /// The impulses of the last step along `n1` and `n2`.
    pub fn get_total_lambda(&self) -> Vector<2> {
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
