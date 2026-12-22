// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::StreamIn;
use std::io::{Result, Write};

/// Limits the movement along one axis.
#[derive(Clone, Debug, Default)]
pub struct AxisConstraintPart {}

impl AxisConstraintPart {
    /// Calculates what does not change in the velocity phase. `bias` is 0 or, for a motor, the negative target velocity.
    pub fn calculate_constraint_properties(
        &mut self,
        bodies: &[BodyStep; 2],
        r1_plus_u: Vec3,
        r2: Vec3,
        axis: Vec3,
        bias: f32,
    ) {
        todo!()
    }

    /// As [`calculate_constraint_properties`](Self::calculate_constraint_properties), with a spring. `c` is the value of the
    /// constraint equation.
    pub fn calculate_constraint_properties_with_frequency_and_damping(
        &mut self,
        delta_time: f32,
        bodies: &[BodyStep; 2],
        r1_plus_u: Vec3,
        r2: Vec3,
        axis: Vec3,
        bias: f32,
        c: f32,
        frequency: f32,
        damping: f32,
    ) {
        todo!()
    }

    /// As the function above, with another definition of the spring.
    pub fn calculate_constraint_properties_with_stiffness_and_damping(
        &mut self,
        delta_time: f32,
        bodies: &[BodyStep; 2],
        r1_plus_u: Vec3,
        r2: Vec3,
        axis: Vec3,
        bias: f32,
        c: f32,
        stiffness: f32,
        damping: f32,
    ) {
        todo!()
    }

    /// As the function above, for a limit: it is hard without stiffness.
    pub fn calculate_constraint_properties_with_settings_for_limit(
        &mut self,
        delta_time: f32,
        bodies: &[BodyStep; 2],
        r1_plus_u: Vec3,
        r2: Vec3,
        axis: Vec3,
        bias: f32,
        c: f32,
        spring_settings: &SpringSettings,
    ) {
        todo!()
    }

    /// As the function above, for a motor: it is off without stiffness and damping.
    pub fn calculate_constraint_properties_with_settings_for_motor(
        &mut self,
        delta_time: f32,
        bodies: &[BodyStep; 2],
        r1_plus_u: Vec3,
        r2: Vec3,
        axis: Vec3,
        bias: f32,
        c: f32,
        spring_settings: &SpringSettings,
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
    pub fn warm_start(&mut self, velocities: &mut VelocityPair, axis: Vec3, warm_start_impulse_ratio: f32) {
        todo!()
    }

    /// One iteration for the velocities. Returns true when an impulse was applied.
    pub fn solve_velocity_constraint(
        &mut self,
        velocities: &mut VelocityPair,
        axis: Vec3,
        min_lambda: f32,
        max_lambda: f32,
    ) -> bool {
        todo!()
    }

    /// One iteration for the positions. Returns true when a body was moved.
    pub fn solve_position_constraint(&self, bodies: &[BodyStep; 2], axis: Vec3, c: f32, baumgarte: f32) -> bool {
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
