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

/// Keeps the distance of two points between a minimum and a maximum.
#[derive(Clone)]
pub struct DistanceConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
}

impl DistanceConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &DistanceConstraintSettings) -> Self {
        todo!()
    }

    /// Sets the minimum and the maximum distance.
    pub fn set_distance(&mut self, min_distance: f32, max_distance: f32) {
        todo!()
    }

    /// The minimum distance.
    pub fn get_min_distance(&self) -> f32 {
        todo!()
    }

    /// The maximum distance.
    pub fn get_max_distance(&self) -> f32 {
        todo!()
    }

    /// The spring of the limits.
    pub fn get_limits_spring_settings(&self) -> &SpringSettings {
        todo!()
    }

    /// The spring of the limits, to change it.
    pub fn get_limits_spring_settings_mut(&mut self) -> &mut SpringSettings {
        todo!()
    }

    /// Sets the spring of the limits.
    pub fn set_limits_spring_settings(&mut self, limits_spring_settings: SpringSettings) {
        todo!()
    }

    /// The linear impulse of the last step.
    pub fn get_total_lambda_position(&self) -> f32 {
        todo!()
    }
}

impl Constraint for DistanceConstraint {
    two_body_constraint!(Distance);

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

impl TwoBodyConstraint for DistanceConstraint {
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
