// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file
#![allow(dead_code)] // Step 0: remove it when the callers exist

//! The physics system and its update. Each file has the jobs of one group.

mod body_pair_queue;
mod ccd;
mod find_collisions;
mod gravity;
mod integrate;
mod process_body_pair;
mod save_state;
mod sleep;
mod solve;
mod step_world;
mod update;

use crate::*;
use rustyjolt_core::sync::{Mutex, RwLock};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Mat44, Vec3};
use std::sync::Arc;

/// Finds the collisions of two bodies during a step, see [`PhysicsSystem::set_sim_collide_body_vs_body`]. The
/// transforms are relative to body 1.
pub type SimCollideBodyVsBody = Arc<
    dyn Fn(BodyRef, BodyRef, Mat44, Mat44, &mut CollideShapeSettings, &mut CollideShapeCollector, ShapeFilterArg)
        + Send
        + Sync,
>;

/// The arguments of [`PhysicsSystem::new`].
#[derive(Clone)]
pub struct PhysicsSystemSettings {
    /// The maximum number of bodies.
    pub max_bodies: u32,
    /// The number of locks for bodies: a power of 2 of at most 64, or 0 for the default.
    pub num_body_mutexes: u32,
    /// The maximum number of pairs of bodies in a step, by their bounding boxes. When there are more, some collisions
    /// are ignored.
    pub max_body_pairs: u32,
    /// The maximum number of contacts in a step. When there are more, some collisions are ignored.
    pub max_contact_constraints: u32,
    /// Gives each object layer a broad phase layer.
    pub broad_phase_layer_interface: Arc<dyn BroadPhaseLayerInterface>,
    /// Decides if an object layer collides with a broad phase layer.
    pub object_vs_broad_phase_layer_filter: Arc<dyn ObjectVsBroadPhaseLayerFilter>,
    /// Decides if two object layers collide.
    pub object_layer_pair_filter: Arc<dyn ObjectLayerPairFilter>,
}

/// A number of [`PhysicsSystemSettings`] is too high or 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum InitError {
    MaxBodies,
    NumBodyMutexes,
}

/// The world: bodies, constraints and their simulation.
pub struct PhysicsSystem {
    shared: Arc<SystemShared>,
}

/// What the jobs of a step also need.
pub(crate) struct SystemShared {
    pub bodies: BodyManager,
    pub broad_phase: Box<dyn BroadPhase>,
    pub contacts: ContactConstraintManager,
    pub constraints: ConstraintManager,
    pub islands: IslandBuilder,
    pub object_vs_broad_phase_layer_filter: Arc<dyn ObjectVsBroadPhaseLayerFilter>,
    pub object_layer_pair_filter: Arc<dyn ObjectLayerPairFilter>,
    pub step_listeners: Mutex<Vec<Arc<dyn PhysicsStepListener>>>,
    pub options: RwLock<Options>,
}

/// What the user can change between two updates. A step has a copy.
#[derive(Clone)]
pub(crate) struct Options {
    pub settings: PhysicsSettings,
    pub gravity: Vec3,
    pub previous_step_delta_time: f32,
    pub sim_shape_filter: Option<Arc<dyn SimShapeFilter>>,
    pub sim_collide_body_vs_body: SimCollideBodyVsBody,
}

impl PhysicsSystem {
    /// The highest maximum number of bodies.
    pub const MAX_BODIES_LIMIT: u32 = BodyID::MAX_BODY_INDEX + 1;

    /// An empty world. The maximum numbers of pairs and contacts are lowered to the limits of C++. C++ calls it `Init`.
    pub fn new(settings: PhysicsSystemSettings) -> Result<Self, InitError> {
        todo!()
    }

    /// Sets the listener for bodies that start or stop moving.
    pub fn set_body_activation_listener(&self, listener: Option<Arc<dyn BodyActivationListener>>) {
        todo!()
    }

    /// The listener.
    pub fn get_body_activation_listener(&self) -> Option<Arc<dyn BodyActivationListener>> {
        todo!()
    }

    /// Sets the listener for contacts.
    pub fn set_contact_listener(&self, listener: Option<Arc<dyn ContactListener>>) {
        todo!()
    }

    /// The listener.
    pub fn get_contact_listener(&self) -> Option<Arc<dyn ContactListener>> {
        todo!()
    }

    /// Sets how the friction of a contact is calculated. The default is `sqrt(f1 * f2)`.
    pub fn set_combine_friction(&self, combine: CombineFunction) {
        todo!()
    }

    /// The function.
    pub fn get_combine_friction(&self) -> CombineFunction {
        todo!()
    }

    /// Sets how the restitution of a contact is calculated. The default is `max(r1, r2)`.
    pub fn set_combine_restitution(&self, combine: CombineFunction) {
        todo!()
    }

    /// The function.
    pub fn get_combine_restitution(&self) -> CombineFunction {
        todo!()
    }

    /// Sets the filter for shapes during a step.
    pub fn set_sim_shape_filter(&self, filter: Option<Arc<dyn SimShapeFilter>>) {
        todo!()
    }

    /// The filter.
    pub fn get_sim_shape_filter(&self) -> Option<Arc<dyn SimShapeFilter>> {
        todo!()
    }

    /// Replaces the function that finds the collisions of two bodies. It can call
    /// [`default_sim_collide_body_vs_body`](Self::default_sim_collide_body_vs_body).
    pub fn set_sim_collide_body_vs_body(&self, function: SimCollideBodyVsBody) {
        todo!()
    }

    /// The function.
    pub fn get_sim_collide_body_vs_body(&self) -> SimCollideBodyVsBody {
        todo!()
    }

    /// Calls [`CollisionDispatch`], and uses the removal of internal edges when a body wants it.
    pub fn default_sim_collide_body_vs_body(
        body1: BodyRef,
        body2: BodyRef,
        center_of_mass_transform1: Mat44,
        center_of_mass_transform2: Mat44,
        settings: &mut CollideShapeSettings,
        collector: &mut CollideShapeCollector,
        shape_filter: ShapeFilterArg,
    ) {
        process_body_pair::default_sim_collide_body_vs_body(
            body1,
            body2,
            [center_of_mass_transform1, center_of_mass_transform2],
            settings,
            collector,
            shape_filter,
        )
    }

    /// Changes the settings of the simulation.
    pub fn set_physics_settings(&self, settings: PhysicsSettings) {
        todo!()
    }

    /// The settings of the simulation.
    pub fn get_physics_settings(&self) -> PhysicsSettings {
        todo!()
    }

    /// Creates, changes and reads bodies.
    pub fn get_body_interface(&self) -> BodyInterface<'_> {
        todo!()
    }

    /// Locks bodies.
    pub fn get_body_lock_interface(&self) -> BodyLockInterface<'_> {
        todo!()
    }

    /// Finds bodies by their bounding boxes, also during a step.
    pub fn get_broad_phase_query(&self) -> &dyn BroadPhaseQuery {
        todo!()
    }

    /// Adds a constraint.
    pub fn add_constraint(&self, constraint: Box<dyn Constraint>) -> ConstraintId {
        todo!()
    }

    /// Takes a constraint out.
    pub fn remove_constraint(&self, id: ConstraintId) -> Option<Box<dyn Constraint>> {
        todo!()
    }

    /// Adds constraints.
    pub fn add_constraints(&self, constraints: Vec<Box<dyn Constraint>>) -> Vec<ConstraintId> {
        todo!()
    }

    /// Takes constraints out.
    pub fn remove_constraints(&self, ids: &[ConstraintId]) -> Vec<Option<Box<dyn Constraint>>> {
        todo!()
    }

    /// All constraints.
    pub fn get_constraints(&self) -> Vec<ConstraintId> {
        todo!()
    }

    /// Reads or changes a constraint, `None` when it does not exist. The constraints are locked during the call.
    pub fn with_constraint<R>(&self, id: ConstraintId, f: impl FnOnce(&mut dyn Constraint) -> R) -> Option<R> {
        todo!()
    }

    /// Makes queries faster after many bodies were added. Do not call it in each update.
    pub fn optimize_broad_phase(&self) -> Result<(), OutOfNodes> {
        todo!()
    }

    /// Adds a listener for the start of a step.
    pub fn add_step_listener(&self, listener: Arc<dyn PhysicsStepListener>) {
        todo!()
    }

    /// Removes a listener. The last one takes its place.
    pub fn remove_step_listener(&self, listener: &Arc<dyn PhysicsStepListener>) {
        todo!()
    }

    /// Changes the gravity.
    pub fn set_gravity(&self, gravity: Vec3) {
        todo!()
    }

    /// The gravity.
    pub fn get_gravity(&self) -> Vec3 {
        todo!()
    }

    /// See [`PhysicsSystemSettings::broad_phase_layer_interface`].
    pub fn get_broad_phase_layer_interface(&self) -> &Arc<dyn BroadPhaseLayerInterface> {
        todo!()
    }

    /// See [`PhysicsSystemSettings::object_vs_broad_phase_layer_filter`].
    pub fn get_object_vs_broad_phase_layer_filter(&self) -> &Arc<dyn ObjectVsBroadPhaseLayerFilter> {
        todo!()
    }

    /// See [`PhysicsSystemSettings::object_layer_pair_filter`].
    pub fn get_object_layer_pair_filter(&self) -> &Arc<dyn ObjectLayerPairFilter> {
        todo!()
    }

    /// Selects what collides with a layer.
    pub fn get_default_broad_phase_layer_filter(&self, layer: ObjectLayer) -> DefaultBroadPhaseLayerFilter<'_> {
        todo!()
    }

    /// Selects what collides with a layer.
    pub fn get_default_layer_filter(&self, layer: ObjectLayer) -> DefaultObjectLayerFilter<'_> {
        todo!()
    }

    /// The number of bodies.
    pub fn get_num_bodies(&self) -> u32 {
        todo!()
    }

    /// The number of bodies that move.
    pub fn get_num_active_bodies(&self, body_type: EBodyType) -> u32 {
        todo!()
    }

    /// The maximum number of bodies.
    pub fn get_max_bodies(&self) -> u32 {
        todo!()
    }

    /// The number of bodies of each kind. It is slow.
    pub fn get_body_stats(&self) -> BodyStats {
        todo!()
    }

    /// All bodies.
    pub fn get_bodies(&self) -> Vec<BodyID> {
        todo!()
    }

    /// The bodies that move, in any order.
    pub fn get_active_bodies(&self, body_type: EBodyType) -> Vec<BodyID> {
        todo!()
    }

    /// If the bodies had a contact in the last step. Contacts of sensors count too.
    pub fn were_bodies_in_contact(&self, id1: BodyID, id2: BodyID) -> bool {
        todo!()
    }

    /// The bounding box of all bodies.
    pub fn get_bounds(&self) -> AABox {
        todo!()
    }
}
