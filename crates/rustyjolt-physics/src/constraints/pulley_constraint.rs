// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, Vec3};
use std::io::Result;
use std::sync::Arc;

/// Links the distances of two bodies from two fixed points, see [`PulleyConstraintSettings`].
#[derive(Clone)]
pub struct PulleyConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
}

impl PulleyConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &PulleyConstraintSettings) -> Self {
        todo!()
    }

    /// Sets the minimum and the maximum length. They must not be negative.
    pub fn set_length(&mut self, min_length: f32, max_length: f32) {
        todo!()
    }

    /// The minimum length.
    pub fn get_min_length(&self) -> f32 {
        todo!()
    }

    /// The maximum length.
    pub fn get_max_length(&self) -> f32 {
        todo!()
    }

    /// The length `length1 + ratio * length2` in the last iteration of the solver.
    pub fn get_current_length(&self) -> f32 {
        todo!()
    }

    /// The linear impulse of the last step.
    pub fn get_total_lambda_position(&self) -> f32 {
        todo!()
    }
}

impl Constraint for PulleyConstraint {
    two_body_constraint!(Pulley);

    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        todo!()
    }

    fn reset_warm_start(&mut self) {
        todo!()
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) {
        todo!()
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        todo!()
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) -> bool {
        todo!()
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, delta_time: f32, baumgarte: f32) -> bool {
        todo!()
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        todo!()
    }
}

impl TwoBodyConstraint for PulleyConstraint {
    fn get_body1(&self) -> BodyID {
        self.body1
    }

    fn get_body2(&self) -> BodyID {
        self.body2
    }

    fn get_constraint_to_body1_matrix(&self) -> Mat44 {
        todo!()
    }

    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        todo!()
    }
}
