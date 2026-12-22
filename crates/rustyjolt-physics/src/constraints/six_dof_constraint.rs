// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, Quat, Vec3};
use std::io::Result;
use std::sync::Arc;

/// Limits each of the 6 degrees of freedom on its own.
///
/// The motors of the translation work in the space of the constraint of body 1, those of the rotation in that of body 2.
#[derive(Clone)]
pub struct SixDOFConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
}

impl SixDOFConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &SixDOFConstraintSettings) -> Self {
        todo!()
    }

    /// Sets the limits of the translation, see [`SixDOFConstraintSettings::limit_min`].
    pub fn set_translation_limits(&mut self, limit_min: Vec3, limit_max: Vec3) {
        todo!()
    }

    /// Sets the limits of the rotation, see [`SixDOFConstraintSettings::limit_min`].
    pub fn set_rotation_limits(&mut self, limit_min: Vec3, limit_max: Vec3) {
        todo!()
    }

    /// The minimum of an axis.
    pub fn get_limits_min(&self, axis: EAxis) -> f32 {
        todo!()
    }

    /// The maximum of an axis.
    pub fn get_limits_max(&self, axis: EAxis) -> f32 {
        todo!()
    }

    /// The minimums of the translation.
    pub fn get_translation_limits_min(&self) -> Vec3 {
        todo!()
    }

    /// The maximums of the translation.
    pub fn get_translation_limits_max(&self) -> Vec3 {
        todo!()
    }

    /// The minimums of the rotation.
    pub fn get_rotation_limits_min(&self) -> Vec3 {
        todo!()
    }

    /// The maximums of the rotation.
    pub fn get_rotation_limits_max(&self) -> Vec3 {
        todo!()
    }

    /// If an axis is fixed.
    pub fn is_fixed_axis(&self, axis: EAxis) -> bool {
        todo!()
    }

    /// If an axis is free.
    pub fn is_free_axis(&self, axis: EAxis) -> bool {
        todo!()
    }

    /// The spring of the limits of a translation axis.
    pub fn get_limits_spring_settings(&self, axis: EAxis) -> &SpringSettings {
        todo!()
    }

    /// Sets the spring of the limits of a translation axis.
    pub fn set_limits_spring_settings(&mut self, axis: EAxis, limits_spring_settings: SpringSettings) {
        todo!()
    }

    /// Sets the maximum force (unit: N) or torque (unit: N m) of the friction.
    pub fn set_max_friction(&mut self, axis: EAxis, friction: f32) {
        todo!()
    }

    /// The maximum force (unit: N) or torque (unit: N m) of the friction.
    pub fn get_max_friction(&self, axis: EAxis) -> f32 {
        todo!()
    }

    /// The present rotation `q` of the constraint: `R2 * constraint_to_body2 = R1 * constraint_to_body1 * q`. See
    /// [`PhysicsSystem::with_constraint_and_bodies`].
    pub fn get_rotation_in_constraint_space(&self, body1: BodyRef, body2: BodyRef) -> Quat {
        todo!()
    }

    /// The settings of a motor.
    pub fn get_motor_settings(&self, axis: EAxis) -> &MotorSettings {
        todo!()
    }

    /// The settings of a motor, to change them.
    pub fn get_motor_settings_mut(&mut self, axis: EAxis) -> &mut MotorSettings {
        todo!()
    }

    /// Turns a motor on or off. Its settings must be valid.
    pub fn set_motor_state(&mut self, axis: EAxis, state: EMotorState) {
        todo!()
    }

    /// What a motor does.
    pub fn get_motor_state(&self, axis: EAxis) -> EMotorState {
        todo!()
    }

    /// Sets the target velocity in the space of the constraint of body 1.
    pub fn set_target_velocity_cs(&mut self, velocity: Vec3) {
        todo!()
    }

    /// The target velocity in the space of the constraint of body 1.
    pub fn get_target_velocity_cs(&self) -> Vec3 {
        todo!()
    }

    /// Sets the target angular velocity in the space of the constraint of body 2.
    pub fn set_target_angular_velocity_cs(&mut self, angular_velocity: Vec3) {
        todo!()
    }

    /// The target angular velocity in the space of the constraint of body 2.
    pub fn get_target_angular_velocity_cs(&self) -> Vec3 {
        todo!()
    }

    /// Sets the target position in the space of the constraint of body 1.
    pub fn set_target_position_cs(&mut self, position: Vec3) {
        todo!()
    }

    /// The target position in the space of the constraint of body 1.
    pub fn get_target_position_cs(&self) -> Vec3 {
        todo!()
    }

    /// Sets the target rotation in the space of the constraint, clamped to the limits.
    pub fn set_target_orientation_cs(&mut self, orientation: Quat) {
        todo!()
    }

    /// The target rotation in the space of the constraint.
    pub fn get_target_orientation_cs(&self) -> Quat {
        todo!()
    }

    /// Sets the target rotation from that of body 2 relative to body 1.
    pub fn set_target_orientation_bs(&mut self, orientation: Quat) {
        todo!()
    }

    /// The linear impulse of the last step.
    pub fn get_total_lambda_position(&self) -> Vec3 {
        todo!()
    }

    /// The angular impulse of the last step of the limits.
    pub fn get_total_lambda_rotation(&self) -> Vec3 {
        todo!()
    }

    /// The linear impulses of the last step of the motors or friction.
    pub fn get_total_lambda_motor_translation(&self) -> Vec3 {
        todo!()
    }

    /// The angular impulses of the last step of the motors or friction.
    pub fn get_total_lambda_motor_rotation(&self) -> Vec3 {
        todo!()
    }
}

impl Constraint for SixDOFConstraint {
    two_body_constraint!(SixDOF);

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

impl TwoBodyConstraint for SixDOFConstraint {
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
