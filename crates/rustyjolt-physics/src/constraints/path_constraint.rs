// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, Vec3, Vector};
use std::io::Result;
use std::sync::Arc;

/// Moves body 2 along a path that is attached to body 1.
#[derive(Clone)]
pub struct PathConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
}

impl PathConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &PathConstraintSettings) -> Self {
        todo!()
    }

    /// Replaces the path. Body 2 is then at `path_fraction`. See [`PhysicsSystem::with_constraint_and_bodies`].
    pub fn set_path(
        &mut self,
        path: Option<Arc<dyn PathConstraintPath>>,
        path_fraction: f32,
        body1: BodyRef,
        body2: BodyRef,
    ) {
        todo!()
    }

    /// The path.
    pub fn get_path(&self) -> Option<&Arc<dyn PathConstraintPath>> {
        todo!()
    }

    /// The present place on the path, from 0 to [`PathConstraintPath::get_path_max_fraction`].
    pub fn get_path_fraction(&self) -> f32 {
        todo!()
    }

    /// Sets the maximum force of the friction (unit: N).
    pub fn set_max_friction_force(&mut self, friction_force: f32) {
        todo!()
    }

    /// The maximum force of the friction (unit: N).
    pub fn get_max_friction_force(&self) -> f32 {
        todo!()
    }

    /// The settings of the motor along the path.
    pub fn get_position_motor_settings(&self) -> &MotorSettings {
        todo!()
    }

    /// The settings of the motor, to change them.
    pub fn get_position_motor_settings_mut(&mut self) -> &mut MotorSettings {
        todo!()
    }

    /// Turns the motor on or off. Its settings must be valid.
    pub fn set_position_motor_state(&mut self, state: EMotorState) {
        todo!()
    }

    /// What the motor does.
    pub fn get_position_motor_state(&self) -> EMotorState {
        todo!()
    }

    /// Sets the target velocity of the motor (unit: m/s).
    pub fn set_target_velocity(&mut self, velocity: f32) {
        todo!()
    }

    /// The target velocity of the motor (unit: m/s).
    pub fn get_target_velocity(&self) -> f32 {
        todo!()
    }

    /// Sets the target place on the path. It must be on the path when the path is not a loop.
    pub fn set_target_path_fraction(&mut self, fraction: f32) {
        todo!()
    }

    /// The target place on the path.
    pub fn get_target_path_fraction(&self) -> f32 {
        todo!()
    }

    /// The linear impulses of the last step perpendicular to the path.
    pub fn get_total_lambda_position(&self) -> Vector<2> {
        todo!()
    }

    /// The linear impulse of the last step at the ends of the path.
    pub fn get_total_lambda_position_limits(&self) -> f32 {
        todo!()
    }

    /// The linear impulse of the last step of the motor or friction.
    pub fn get_total_lambda_motor(&self) -> f32 {
        todo!()
    }

    /// The angular impulses of the last step when a rotation around one axis is possible.
    pub fn get_total_lambda_rotation_hinge(&self) -> Vector<2> {
        todo!()
    }

    /// The angular impulse of the last step when no rotation is possible.
    pub fn get_total_lambda_rotation(&self) -> Vec3 {
        todo!()
    }
}

impl Constraint for PathConstraint {
    two_body_constraint!(@ Path);

    fn is_active(&self, bodies: Bodies) -> bool {
        todo!()
    }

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

impl TwoBodyConstraint for PathConstraint {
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
