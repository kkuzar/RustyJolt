// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::Vec3;
use std::any::Any;

/// What a [`PhysicsStepListener`] can read and change. C++ calls it `PhysicsStepListenerContext`.
///
/// [`body_interface`](Self::body_interface) has no functions to add, remove or move bodies or to change their shape,
/// because C++ does not allow that here.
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
        body_interface: BodyInterface<'a, InStep<'a>>,
        constraints: &'a ConstraintList,
        layer_filters: LayerFilters<'a>,
    ) -> Self {
        Self { step, delta_time, is_first_step, is_last_step, gravity, body_interface, constraints, layer_filters }
    }

    /// See [`PhysicsSystem::get_default_broad_phase_layer_filter`].
    pub fn get_default_broad_phase_layer_filter(&self, layer: ObjectLayer) -> DefaultBroadPhaseLayerFilter<'a> {
        DefaultBroadPhaseLayerFilter { object_vs_broad_phase_layer_filter: self.layer_filters.0, layer }
    }

    /// See [`PhysicsSystem::get_default_layer_filter`].
    pub fn get_default_layer_filter(&self, layer: ObjectLayer) -> DefaultObjectLayerFilter<'a> {
        DefaultObjectLayerFilter { object_layer_pair_filter: self.layer_filters.1, layer }
    }

    /// Changes a body without activating it, `None` when it does not exist. When two listeners change one body, the
    /// last one wins, and the order is not fixed.
    pub fn body_mut(&self, id: BodyID) -> Option<BodyStep<'a>> {
        self.step.body(id).map(BodyStep::for_listener)
    }

    /// The interface for this step: it takes no lock, and has only the functions that C++ allows in a listener.
    pub fn body_interface(&self) -> BodyInterface<'a, InStep<'a>> {
        self.body_interface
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
