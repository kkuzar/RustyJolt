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

/// What [`SliderConstraint::get_current_position`] needs, without the constraint.
#[derive(Clone, Copy, Debug)]
pub struct SliderReference {
    /// Body 1 of the slider.
    pub body1: BodyID,
    /// Body 2 of the slider.
    pub body2: BodyID,
    /// The position on body 1 relative to its center of mass.
    pub local_space_position1: Vec3,
    /// The position on body 2 relative to its center of mass.
    pub local_space_position2: Vec3,
    /// The slider axis relative to body 1.
    pub local_space_slider_axis1: Vec3,
}

impl SliderReference {
    /// See [`SliderConstraint::get_current_position`].
    pub fn get_current_position(&self, body1: BodyRef, body2: BodyRef) -> f32 {
        todo!()
    }

    /// See [`Constraint::notify_shape_changed`].
    pub fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        todo!()
    }
}

/// Removes all degrees of freedom but the translation along one axis.
#[derive(Clone)]
pub struct SliderConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
}

impl SliderConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &SliderConstraintSettings) -> Self {
        todo!()
    }

    /// The distance from the rest position (unit: m). See [`PhysicsSystem::with_constraint_and_bodies`].
    pub fn get_current_position(&self, body1: BodyRef, body2: BodyRef) -> f32 {
        todo!()
    }

    /// For [`RackAndPinionConstraint::set_constraints`]. Call that again after [`Constraint::notify_shape_changed`].
    pub fn get_reference(&self) -> SliderReference {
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

    /// Sets the target of the motor (unit: m/s).
    pub fn set_target_velocity(&mut self, velocity: f32) {
        todo!()
    }

    /// The target velocity of the motor (unit: m/s).
    pub fn get_target_velocity(&self) -> f32 {
        todo!()
    }

    /// Sets the target of the motor (unit: m), clamped to the limits.
    pub fn set_target_position(&mut self, position: f32) {
        todo!()
    }

    /// The target position of the motor (unit: m).
    pub fn get_target_position(&self) -> f32 {
        todo!()
    }

    /// Sets the limits (unit: m): the minimum at most 0 and the maximum at least 0.
    pub fn set_limits(&mut self, limits_min: f32, limits_max: f32) {
        todo!()
    }

    /// The minimum position (unit: m).
    pub fn get_limits_min(&self) -> f32 {
        todo!()
    }

    /// The maximum position (unit: m).
    pub fn get_limits_max(&self) -> f32 {
        todo!()
    }

    /// If the position is limited.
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

    /// The linear impulses of the last step perpendicular to the axis.
    pub fn get_total_lambda_position(&self) -> Vector<2> {
        todo!()
    }

    /// The linear impulse of the last step of the limits.
    pub fn get_total_lambda_position_limits(&self) -> f32 {
        todo!()
    }

    /// The angular impulse of the last step.
    pub fn get_total_lambda_rotation(&self) -> Vec3 {
        todo!()
    }

    /// The linear impulse of the last step of the motor or friction.
    pub fn get_total_lambda_motor(&self) -> f32 {
        todo!()
    }
}

impl Constraint for SliderConstraint {
    two_body_constraint!(Slider);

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

impl TwoBodyConstraint for SliderConstraint {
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
