// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, Quat, Vec3, Vector};
use std::io::Result;
use std::sync::Arc;

/// What [`HingeConstraint::get_current_angle`] needs, without the constraint. It never changes.
#[derive(Clone, Copy, Debug)]
pub struct HingeReference {
    /// Body 1 of the hinge.
    pub body1: BodyID,
    /// Body 2 of the hinge.
    pub body2: BodyID,
    /// The inverse of the rotation from body 1 to body 2 at the angle 0.
    pub inv_initial_orientation: Quat,
    /// The hinge axis relative to body 1.
    pub local_space_hinge_axis1: Vec3,
}

impl HingeReference {
    /// See [`HingeConstraint::get_current_angle`].
    pub fn get_current_angle(&self, body1: BodyRef, body2: BodyRef) -> f32 {
        todo!()
    }
}

/// Removes all degrees of freedom but the rotation around one axis.
#[derive(Clone)]
pub struct HingeConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
}

impl HingeConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &HingeConstraintSettings) -> Self {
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

    /// The hinge axis relative to body 1.
    pub fn get_local_space_hinge_axis1(&self) -> Vec3 {
        todo!()
    }

    /// The hinge axis relative to body 2.
    pub fn get_local_space_hinge_axis2(&self) -> Vec3 {
        todo!()
    }

    /// The normal axis relative to body 1.
    pub fn get_local_space_normal_axis1(&self) -> Vec3 {
        todo!()
    }

    /// The normal axis relative to body 2.
    pub fn get_local_space_normal_axis2(&self) -> Vec3 {
        todo!()
    }

    /// The angle from the rest position (unit: rad). See [`PhysicsSystem::with_constraint_and_bodies`].
    pub fn get_current_angle(&self, body1: BodyRef, body2: BodyRef) -> f32 {
        todo!()
    }

    /// For [`GearConstraint::set_constraints`] and [`RackAndPinionConstraint::set_constraints`].
    pub fn get_reference(&self) -> HingeReference {
        todo!()
    }

    /// Sets the maximum torque of the friction (unit: N m).
    pub fn set_max_friction_torque(&mut self, friction_torque: f32) {
        todo!()
    }

    /// The maximum torque of the friction (unit: N m).
    pub fn get_max_friction_torque(&self) -> f32 {
        todo!()
    }

    /// The settings of the motor.
    pub fn get_motor_settings(&self) -> &MotorSettings {
        todo!()
    }

    /// The settings of the motor, to change them.
    pub fn get_motor_settings_mut(&mut self) -> &mut MotorSettings {
        todo!()
    }

    /// Turns the motor on or off. Its settings must be valid.
    pub fn set_motor_state(&mut self, state: EMotorState) {
        todo!()
    }

    /// What the motor does.
    pub fn get_motor_state(&self) -> EMotorState {
        todo!()
    }

    /// Sets the target of the motor (unit: rad/s).
    pub fn set_target_angular_velocity(&mut self, angular_velocity: f32) {
        todo!()
    }

    /// The target velocity of the motor (unit: rad/s).
    pub fn get_target_angular_velocity(&self) -> f32 {
        todo!()
    }

    /// Sets the target of the motor (unit: rad), clamped to the limits.
    pub fn set_target_angle(&mut self, angle: f32) {
        todo!()
    }

    /// The target angle of the motor (unit: rad).
    pub fn get_target_angle(&self) -> f32 {
        todo!()
    }

    /// Sets the target angle from the rotation of body 2 relative to body 1. It can be wrong when the rotation is not around
    /// the hinge axis.
    pub fn set_target_orientation_bs(&mut self, orientation: Quat) {
        todo!()
    }

    /// Sets the limits (unit: rad): the minimum from -π to 0 and the maximum from 0 to π.
    pub fn set_limits(&mut self, limits_min: f32, limits_max: f32) {
        todo!()
    }

    /// The minimum angle (unit: rad).
    pub fn get_limits_min(&self) -> f32 {
        todo!()
    }

    /// The maximum angle (unit: rad).
    pub fn get_limits_max(&self) -> f32 {
        todo!()
    }

    /// If the angle is limited.
    pub fn has_limits(&self) -> bool {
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
    pub fn get_total_lambda_position(&self) -> Vec3 {
        todo!()
    }

    /// The angular impulses of the last step that keep the axis.
    pub fn get_total_lambda_rotation(&self) -> Vector<2> {
        todo!()
    }

    /// The angular impulse of the last step of the limits.
    pub fn get_total_lambda_rotation_limits(&self) -> f32 {
        todo!()
    }

    /// The angular impulse of the last step of the motor or friction.
    pub fn get_total_lambda_motor(&self) -> f32 {
        todo!()
    }
}

impl Constraint for HingeConstraint {
    two_body_constraint!(Hinge);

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

impl TwoBodyConstraint for HingeConstraint {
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
