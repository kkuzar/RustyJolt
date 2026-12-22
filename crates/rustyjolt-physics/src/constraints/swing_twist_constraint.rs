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

/// Holds two bodies together at one point and limits the swing and the twist. It is for the joints of humans.
#[derive(Clone)]
pub struct SwingTwistConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
}

impl SwingTwistConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &SwingTwistConstraintSettings) -> Self {
        todo!()
    }

    /// The position on body 1 relative to its center of mass.
    pub fn get_local_space_position1(&self) -> Vec3 {
        todo!()
    }

    /// The position on body 2 relative to its center of mass.
    pub fn get_local_space_position2(&self) -> Vec3 {
        todo!()
    }

    /// From the space of the constraint to that of body 1.
    pub fn get_constraint_to_body1(&self) -> Quat {
        todo!()
    }

    /// From the space of the constraint to that of body 2.
    pub fn get_constraint_to_body2(&self) -> Quat {
        todo!()
    }

    /// The limit of the swing around the normal axis (unit: rad).
    pub fn get_normal_half_cone_angle(&self) -> f32 {
        todo!()
    }

    /// Sets the limit of the swing around the normal axis (unit: rad).
    pub fn set_normal_half_cone_angle(&mut self, angle: f32) {
        todo!()
    }

    /// The limit of the swing around the plane axis (unit: rad).
    pub fn get_plane_half_cone_angle(&self) -> f32 {
        todo!()
    }

    /// Sets the limit of the swing around the plane axis (unit: rad).
    pub fn set_plane_half_cone_angle(&mut self, angle: f32) {
        todo!()
    }

    /// The minimum twist (unit: rad).
    pub fn get_twist_min_angle(&self) -> f32 {
        todo!()
    }

    /// Sets the minimum twist (unit: rad).
    pub fn set_twist_min_angle(&mut self, angle: f32) {
        todo!()
    }

    /// The maximum twist (unit: rad).
    pub fn get_twist_max_angle(&self) -> f32 {
        todo!()
    }

    /// Sets the maximum twist (unit: rad).
    pub fn set_twist_max_angle(&mut self, angle: f32) {
        todo!()
    }

    /// The settings of the motor of the swing.
    pub fn get_swing_motor_settings(&self) -> &MotorSettings {
        todo!()
    }

    /// The settings of the motor of the swing, to change them.
    pub fn get_swing_motor_settings_mut(&mut self) -> &mut MotorSettings {
        todo!()
    }

    /// The settings of the motor of the twist.
    pub fn get_twist_motor_settings(&self) -> &MotorSettings {
        todo!()
    }

    /// The settings of the motor of the twist, to change them.
    pub fn get_twist_motor_settings_mut(&mut self) -> &mut MotorSettings {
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

    /// Turns the motor of the swing on or off. Its settings must be valid.
    pub fn set_swing_motor_state(&mut self, state: EMotorState) {
        todo!()
    }

    /// What the motor of the swing does.
    pub fn get_swing_motor_state(&self) -> EMotorState {
        todo!()
    }

    /// Turns the motor of the twist on or off. Its settings must be valid.
    pub fn set_twist_motor_state(&mut self, state: EMotorState) {
        todo!()
    }

    /// What the motor of the twist does.
    pub fn get_twist_motor_state(&self) -> EMotorState {
        todo!()
    }

    /// Sets the target angular velocity of body 2 in the space of the constraint of body 2.
    pub fn set_target_angular_velocity_cs(&mut self, angular_velocity: Vec3) {
        todo!()
    }

    /// The target angular velocity of body 2 in the space of the constraint of body 2.
    pub fn get_target_angular_velocity_cs(&self) -> Vec3 {
        todo!()
    }

    /// Sets the target angular velocity of body 2 in the space of body 2.
    pub fn set_target_angular_velocity_bs(&mut self, angular_velocity: Vec3) {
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

    /// The present rotation `q` of the constraint: `R2 * constraint_to_body2 = R1 * constraint_to_body1 * q`. See
    /// [`PhysicsSystem::with_constraint_and_bodies`].
    pub fn get_rotation_in_constraint_space(&self, body1: BodyRef, body2: BodyRef) -> Quat {
        todo!()
    }

    /// The linear impulse of the last step.
    pub fn get_total_lambda_position(&self) -> Vec3 {
        todo!()
    }

    /// The angular impulse of the last step of the twist.
    pub fn get_total_lambda_twist(&self) -> f32 {
        todo!()
    }

    /// The angular impulse of the last step of the swing around Y.
    pub fn get_total_lambda_swing_y(&self) -> f32 {
        todo!()
    }

    /// The angular impulse of the last step of the swing around Z.
    pub fn get_total_lambda_swing_z(&self) -> f32 {
        todo!()
    }

    /// The angular impulses of the last step of the motors or friction.
    pub fn get_total_lambda_motor(&self) -> Vec3 {
        todo!()
    }
}

impl Constraint for SwingTwistConstraint {
    two_body_constraint!(SwingTwist);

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

impl TwoBodyConstraint for SwingTwistConstraint {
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
