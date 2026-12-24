// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::{Quat, RVec3, Vec3};
use std::any::Any;

/// The default of `IsNearZero` in C++.
const NEAR_ZERO: f32 = 1.0e-12;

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
    body_interface: BodyInterface<'a, InStep<'a>>,
    constraints: &'a ConstraintList,
    layer_filters: LayerFilters<'a>,
}

/// What [`PhysicsSystem`] has for its default filters.
pub(crate) type LayerFilters<'a> = (&'a dyn ObjectVsBroadPhaseLayerFilter, &'a dyn ObjectLayerPairFilter);

impl<'a> StepListenerContext<'a> {
    /// The step makes it.
    pub(crate) fn new(
        step: StepContext<'a>,
        (delta_time, gravity): (f32, Vec3),
        (is_first_step, is_last_step): (bool, bool),
        active_bodies: &'a ActiveBodies,
        body_interface: BodyInterface<'a, InStep<'a>>,
        constraints: &'a ConstraintList,
        layer_filters: LayerFilters<'a>,
    ) -> Self {
        Self { step, delta_time, is_first_step, is_last_step, gravity, active_bodies, body_interface, constraints, layer_filters }
    }

    /// See [`PhysicsSystem::get_default_broad_phase_layer_filter`].
    pub fn get_default_broad_phase_layer_filter(&self, layer: ObjectLayer) -> DefaultBroadPhaseLayerFilter<'a> {
        DefaultBroadPhaseLayerFilter { object_vs_broad_phase_layer_filter: self.layer_filters.0, layer }
    }

    /// See [`PhysicsSystem::get_default_layer_filter`].
    pub fn get_default_layer_filter(&self, layer: ObjectLayer) -> DefaultObjectLayerFilter<'a> {
        DefaultObjectLayerFilter { object_layer_pair_filter: self.layer_filters.1, layer }
    }

    /// As in [`BodyInterface`]: `f` changes a body that is not static, and returns the velocities that can activate it.
    fn velocity<const N: usize>(&self, id: BodyID, f: impl FnOnce(BodyStep) -> [Vec3; N]) {
        if let Some(body) = self.body_mut(id).filter(|body| !body.is_static()) {
            let is_moving = f(body).iter().any(|velocity| !velocity.is_near_zero(NEAR_ZERO));
            if is_moving && !body.is_active() {
                self.activate_bodies(&[id]);
            }
        }
    }

    fn force(&self, id: BodyID, activation: EActivation, f: impl FnOnce(BodyStep)) {
        let activate = activation == EActivation::Activate;
        if let Some(body) = self.body_mut(id).filter(|body| body.is_dynamic() && (activate || body.is_active())) {
            f(body);
            if activate && body.is_active() {
                body.reset_sleep_timer();
            } else if activate {
                self.activate_bodies(&[id]);
            }
        }
    }

    fn impulse(&self, id: BodyID, f: impl FnOnce(BodyStep)) {
        if let Some(body) = self.body_mut(id).filter(|body| body.is_dynamic()) {
            f(body);
            if !body.is_active() {
                self.activate_bodies(&[id]);
            }
        }
    }

    /// The interface for this step: it takes no lock, and has only the functions that C++ allows in a listener.
    pub fn body_interface(&self) -> BodyInterface<'a, InStep<'a>> {
        self.body_interface
    }

    /// Changes a body without activating it, `None` when it does not exist. When two listeners change one body, the
    /// last one wins, and the order is not fixed.
    pub fn body_mut(&self, id: BodyID) -> Option<BodyStep<'a>> {
        self.step.body(id).map(BodyStep::for_listener)
    }

    /// See [`BodyInterface::activate_bodies`].
    pub fn activate_bodies(&self, ids: &[BodyID]) {
        self.active_bodies.activate(self.step.bodies(), ids);
    }

    /// See [`BodyInterface::is_active`].
    pub fn is_active(&self, id: BodyID) -> bool {
        self.step.body(id).is_some_and(BodyRef::is_active)
    }

    /// See [`BodyInterface::set_linear_and_angular_velocity`].
    pub fn set_linear_and_angular_velocity(&self, id: BodyID, linear_velocity: Vec3, angular_velocity: Vec3) {
        self.velocity(id, |body| {
            body.set_linear_velocity_clamped(linear_velocity);
            body.set_angular_velocity_clamped(angular_velocity);
            [linear_velocity, angular_velocity]
        });
    }

    /// See [`BodyInterface::set_linear_velocity`].
    pub fn set_linear_velocity(&self, id: BodyID, linear_velocity: Vec3) {
        self.velocity(id, |body| {
            body.set_linear_velocity_clamped(linear_velocity);
            [linear_velocity]
        });
    }

    /// See [`BodyInterface::add_linear_velocity`].
    pub fn add_linear_velocity(&self, id: BodyID, linear_velocity: Vec3) {
        self.velocity(id, |body| {
            body.set_linear_velocity_clamped(body.get_linear_velocity() + linear_velocity);
            [body.get_linear_velocity()]
        });
    }

    /// See [`BodyInterface::add_linear_and_angular_velocity`].
    pub fn add_linear_and_angular_velocity(&self, id: BodyID, linear_velocity: Vec3, angular_velocity: Vec3) {
        self.velocity(id, |body| {
            body.set_linear_velocity_clamped(body.get_linear_velocity() + linear_velocity);
            body.set_angular_velocity_clamped(body.get_angular_velocity() + angular_velocity);
            [body.get_linear_velocity(), body.get_angular_velocity()]
        });
    }

    /// See [`BodyInterface::set_angular_velocity`].
    pub fn set_angular_velocity(&self, id: BodyID, angular_velocity: Vec3) {
        self.velocity(id, |body| {
            body.set_angular_velocity_clamped(angular_velocity);
            [angular_velocity]
        });
    }

    /// See [`BodyInterface::move_kinematic`].
    pub fn move_kinematic(&self, id: BodyID, target_position: RVec3, target_rotation: Quat, delta_time: f32) {
        self.velocity(id, |body| {
            body.move_kinematic(target_position, target_rotation, delta_time);
            [body.get_linear_velocity(), body.get_angular_velocity()]
        });
    }

    /// See [`BodyInterface::add_force`].
    pub fn add_force(&self, id: BodyID, force: Vec3, activation: EActivation) {
        self.force(id, activation, |body| body.add_force(force));
    }

    /// See [`BodyInterface::add_force_at`].
    pub fn add_force_at(&self, id: BodyID, force: Vec3, point: RVec3, activation: EActivation) {
        self.force(id, activation, |body| body.add_force_at(force, point));
    }

    /// See [`BodyInterface::add_torque`].
    pub fn add_torque(&self, id: BodyID, torque: Vec3, activation: EActivation) {
        self.force(id, activation, |body| body.add_torque(torque));
    }

    /// See [`BodyInterface::add_impulse`].
    pub fn add_impulse(&self, id: BodyID, impulse: Vec3) {
        self.impulse(id, |body| body.add_impulse(impulse));
    }

    /// See [`BodyInterface::add_impulse_at`].
    pub fn add_impulse_at(&self, id: BodyID, impulse: Vec3, point: RVec3) {
        self.impulse(id, |body| body.add_impulse_at(impulse, point));
    }

    /// See [`BodyInterface::add_angular_impulse`].
    pub fn add_angular_impulse(&self, id: BodyID, angular_impulse: Vec3) {
        self.impulse(id, |body| body.add_angular_impulse(angular_impulse));
    }

    /// See [`PhysicsSystem::with_constraint`]. `f` must not call it for the same constraint.
    pub fn with_constraint<R>(&self, id: ConstraintId, f: impl FnOnce(&mut dyn Constraint) -> R) -> Option<R> {
        self.constraints.with_constraint(id, f)
    }

    /// See [`PhysicsSystem::with_constraint_as`].
    pub fn with_constraint_as<C: Constraint, R>(&self, id: ConstraintId, f: impl FnOnce(&mut C) -> R) -> Option<R> {
        self.with_constraint(id, |constraint| (constraint as &mut dyn Any).downcast_mut().map(f))?
    }

    /// See [`PhysicsSystem::with_constraint_and_bodies`].
    pub fn with_constraint_and_bodies<C: TwoBodyConstraint, R>(
        &self,
        id: ConstraintId,
        f: impl FnOnce(&mut C, BodyRef, BodyRef) -> R,
    ) -> Option<R> {
        self.with_constraint_as(id, |constraint: &mut C| {
            let body = |id: BodyID| if id.is_invalid() { Some(Body::fixed_to_world()) } else { self.step.body(id) };
            let (body1, body2) = (body(constraint.get_body1())?, body(constraint.get_body2())?);
            Some(f(constraint, body1, body2))
        })?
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
