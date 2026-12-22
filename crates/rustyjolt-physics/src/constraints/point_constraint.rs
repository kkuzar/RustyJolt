// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, RVec3, Vec3};
use std::io::Result;
use std::sync::Arc;

/// Holds two bodies together at one point. It removes 3 degrees of freedom.
#[derive(Clone)]
pub struct PointConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
}

impl PointConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &PointConstraintSettings) -> Self {
        todo!()
    }

    /// Moves the position on body 1. The constraint must be between `body1` and another body.
    pub fn set_point1(&mut self, space: EConstraintSpace, point1: RVec3, body1: BodyRef) {
        todo!()
    }

    /// Moves the position on body 2.
    pub fn set_point2(&mut self, space: EConstraintSpace, point2: RVec3, body2: BodyRef) {
        todo!()
    }

    /// The position on body 1 relative to its center of mass.
    pub fn get_local_space_point1(&self) -> Vec3 {
        todo!()
    }

    /// The position on body 2 relative to its center of mass.
    pub fn get_local_space_point2(&self) -> Vec3 {
        todo!()
    }

    /// The linear impulse of the last step.
    pub fn get_total_lambda_position(&self) -> Vec3 {
        todo!()
    }
}

impl Constraint for PointConstraint {
    two_body_constraint!(Point);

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

impl TwoBodyConstraint for PointConstraint {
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
