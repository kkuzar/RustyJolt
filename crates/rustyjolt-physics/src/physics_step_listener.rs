// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables, dead_code)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_math::{Quat, RVec3, Vec3};

/// What a [`PhysicsStepListener`] can read and change. C++ calls it `PhysicsStepListenerContext`.
///
/// It has no functions to add, remove or move bodies or to change their shape, because C++ does not allow that here.
#[derive(Clone, Copy)]
pub struct StepListenerContext<'a> {
    /// The bodies and queries.
    pub step: StepContext<'a>,
    /// The time of the collision step.
    pub delta_time: f32,
    /// If this is the first collision step of the update.
    pub is_first_step: bool,
    /// If this is the last collision step of the update.
    pub is_last_step: bool,
    /// The gravity of the physics system.
    pub gravity: Vec3,
    active_bodies: &'a ActiveBodies,
    constraints: &'a ConstraintList,
}

impl<'a> StepListenerContext<'a> {
    /// The step makes it.
    pub(crate) fn new(
        step: StepContext<'a>,
        (delta_time, gravity): (f32, Vec3),
        (is_first_step, is_last_step): (bool, bool),
        active_bodies: &'a ActiveBodies,
        constraints: &'a ConstraintList,
    ) -> Self {
        Self { step, delta_time, is_first_step, is_last_step, gravity, active_bodies, constraints }
    }

    /// Changes a body without activating it, `None` when it does not exist. When two listeners change one body, the
    /// last one wins, and the order is not fixed.
    pub fn body_mut(&self, id: BodyID) -> Option<BodyStep<'a>> {
        todo!()
    }

    /// See [`BodyInterface::activate_bodies`].
    pub fn activate_bodies(&self, ids: &[BodyID]) {
        todo!()
    }

    /// See [`BodyInterface::is_active`].
    pub fn is_active(&self, id: BodyID) -> bool {
        todo!()
    }

    /// See [`BodyInterface::set_linear_and_angular_velocity`].
    pub fn set_linear_and_angular_velocity(&self, id: BodyID, linear_velocity: Vec3, angular_velocity: Vec3) {
        todo!()
    }

    /// See [`BodyInterface::set_linear_velocity`].
    pub fn set_linear_velocity(&self, id: BodyID, linear_velocity: Vec3) {
        todo!()
    }

    /// See [`BodyInterface::add_linear_velocity`].
    pub fn add_linear_velocity(&self, id: BodyID, linear_velocity: Vec3) {
        todo!()
    }

    /// See [`BodyInterface::add_linear_and_angular_velocity`].
    pub fn add_linear_and_angular_velocity(&self, id: BodyID, linear_velocity: Vec3, angular_velocity: Vec3) {
        todo!()
    }

    /// See [`BodyInterface::set_angular_velocity`].
    pub fn set_angular_velocity(&self, id: BodyID, angular_velocity: Vec3) {
        todo!()
    }

    /// See [`BodyInterface::move_kinematic`].
    pub fn move_kinematic(&self, id: BodyID, target_position: RVec3, target_rotation: Quat, delta_time: f32) {
        todo!()
    }

    /// See [`BodyInterface::add_force`].
    pub fn add_force(&self, id: BodyID, force: Vec3, activation: EActivation) {
        todo!()
    }

    /// See [`BodyInterface::add_force_at`].
    pub fn add_force_at(&self, id: BodyID, force: Vec3, point: RVec3, activation: EActivation) {
        todo!()
    }

    /// See [`BodyInterface::add_torque`].
    pub fn add_torque(&self, id: BodyID, torque: Vec3, activation: EActivation) {
        todo!()
    }

    /// See [`BodyInterface::add_impulse`].
    pub fn add_impulse(&self, id: BodyID, impulse: Vec3) {
        todo!()
    }

    /// See [`BodyInterface::add_impulse_at`].
    pub fn add_impulse_at(&self, id: BodyID, impulse: Vec3, point: RVec3) {
        todo!()
    }

    /// See [`BodyInterface::add_angular_impulse`].
    pub fn add_angular_impulse(&self, id: BodyID, angular_impulse: Vec3) {
        todo!()
    }

    /// See [`PhysicsSystem::with_constraint`]. `f` must not call it for the same constraint.
    pub fn with_constraint<R>(&self, id: ConstraintId, f: impl FnOnce(&mut dyn Constraint) -> R) -> Option<R> {
        todo!()
    }
}

/// Gets a call before each collision step. The user implements it.
///
/// Several threads call listeners at the same time. All bodies are locked, so a function of the physics system that
/// locks panics: use the context.
pub trait PhysicsStepListener: Send + Sync {
    /// A collision step starts.
    fn on_step(&self, context: &StepListenerContext);
}
