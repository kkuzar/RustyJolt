// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::StreamIn;
use std::io::{Result, Write};

/// Links the movement of body 1 along `n1` to that of body 2 along `n2`. As in C++, a kinematic body counts with its mass.
#[derive(Clone, Debug, Default)]
pub struct IndependentAxisConstraintPart {}

impl IndependentAxisConstraintPart {
    /// Calculates what does not change in the velocity phase.
    pub fn calculate_constraint_properties(
        &mut self,
        bodies: &[BodyStep; 2],
        r1: Vec3,
        n1: Vec3,
        r2: Vec3,
        n2: Vec3,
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
    pub fn warm_start(
        &mut self,
        velocities: &mut VelocityPair,
        n1: Vec3,
        n2: Vec3,
        ratio: f32,
        warm_start_impulse_ratio: f32,
    ) {
        todo!()
    }

    /// One iteration for the velocities. Returns true when an impulse was applied.
    pub fn solve_velocity_constraint(
        &mut self,
        velocities: &mut VelocityPair,
        n1: Vec3,
        n2: Vec3,
        ratio: f32,
        min_lambda: f32,
        max_lambda: f32,
    ) -> bool {
        todo!()
    }

    /// One iteration for the positions. Returns true when a body was moved.
    pub fn solve_position_constraint(
        &self,
        bodies: &[BodyStep; 2],
        n1: Vec3,
        n2: Vec3,
        ratio: f32,
        c: f32,
        baumgarte: f32,
    ) -> bool {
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
