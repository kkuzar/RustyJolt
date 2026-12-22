// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::StreamIn;
use std::io::{Result, Write};

/// Links the rotation of body 1 to the translation of body 2: `w1 = ratio * v2`. Both bodies must be dynamic.
#[derive(Clone, Debug, Default)]
pub struct RackAndPinionConstraintPart {}

impl RackAndPinionConstraintPart {
    /// Calculates what does not change in the velocity phase. The axes are in world space.
    pub fn calculate_constraint_properties(
        &mut self,
        bodies: &[BodyStep; 2],
        hinge_axis: Vec3,
        slider_axis: Vec3,
        ratio: f32,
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
    pub fn solve_velocity_constraint(
        &mut self,
        velocities: &mut VelocityPair,
        hinge_axis: Vec3,
        slider_axis: Vec3,
        ratio: f32,
    ) -> bool {
        todo!()
    }

    /// One iteration for the positions. Returns true when a body was moved.
    pub fn solve_position_constraint(&self, bodies: &[BodyStep; 2], c: f32, baumgarte: f32) -> bool {
        todo!()
    }

    /// The impulse of the last step, for the direction of the constraint.
    pub fn get_total_lambda(&self) -> f32 {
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
