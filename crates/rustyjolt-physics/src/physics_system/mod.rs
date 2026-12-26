// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The physics system and its update. Each file has the jobs of one group.

mod body_pair_queue;
mod ccd;
#[cfg(feature = "debug-renderer")]
mod draw;
mod find_collisions;
mod gravity;
mod integrate;
mod process_body_pair;
mod save_state;
mod sleep;
mod soft_body;
mod solve;
mod step_world;
mod update;

use crate::soft_body::SoftBodyContactListener;
use crate::*;
use physics_lock::EPhysicsLockTypes;
use rustyjolt_core::sync::{Mutex, MutexGuard, RwLock, RwLockReadGuard, lock};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Mat44, Vec3};
use std::any::Any;
use std::sync::{Arc, PoisonError};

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

impl std::fmt::Display for InitError {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.write_str(match self {
            Self::MaxBodies => "the maximum number of bodies is too high or 0",
            Self::NumBodyMutexes => "the number of body mutexes is not valid",
        })
    }
}

impl std::error::Error for InitError {}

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
    /// The first lock of an update, for its whole time.
    pub update_lock: Mutex<()>,
    pub step_listeners: Mutex<Vec<Arc<dyn PhysicsStepListener>>>,
    pub options: RwLock<Options>,
}

impl SystemShared {
    fn bodies_in_broad_phase(&self, bodies: Bodies) -> Vec<BodyID> {
        let mut ids = self.bodies.get_body_ids();
        ids.retain(|&id| bodies.try_get(id).is_some_and(BodyRef::is_in_broad_phase));
        ids
    }
}

/// What the user can change between two updates. A step has a copy.
#[derive(Clone)]
pub(crate) struct Options {
    pub settings: PhysicsSettings,
    pub gravity: Vec3,
    pub previous_step_delta_time: f32,
    pub sim_shape_filter: Option<Arc<dyn SimShapeFilter>>,
    pub sim_collide_body_vs_body: SimCollideBodyVsBody,
    #[cfg(feature = "debug-renderer")]
    pub debug_draw: Option<Arc<crate::draw::StepDraw>>,
    pub soft_body_contact_listener: Option<Arc<dyn SoftBodyContactListener>>,
    #[cfg(test)]
    pub before_job: Option<Arc<dyn Fn(u32, &'static str) + Send + Sync>>,
}

impl PhysicsSystem {
    /// The highest maximum number of bodies.
    pub const MAX_BODIES_LIMIT: u32 = BodyID::MAX_BODY_INDEX + 1;

    /// A higher [`max_body_pairs`](PhysicsSystemSettings::max_body_pairs) is lowered to this. C++: `cMaxBodyPairsLimit`,
    /// with its own value.
    pub const MAX_BODY_PAIRS_LIMIT: u32 = MAX_BODY_PAIRS_LIMIT;

    /// The same for [`max_contact_constraints`](PhysicsSystemSettings::max_contact_constraints). C++:
    /// `cMaxContactConstraintsLimit`, with its own value.
    pub const MAX_CONTACT_CONSTRAINTS_LIMIT: u32 = MAX_CONTACT_CONSTRAINTS_LIMIT;

    /// An empty world. The maximum numbers of pairs and contacts are lowered to the limits of C++. C++ calls it `Init`.
    pub fn new(settings: PhysicsSystemSettings) -> Result<Self, InitError> {
        if !(1..=Self::MAX_BODIES_LIMIT).contains(&settings.max_bodies) {
            return Err(InitError::MaxBodies);
        }
        let num_body_mutexes = settings.num_body_mutexes;
        if num_body_mutexes != 0 && !(num_body_mutexes.is_power_of_two() && num_body_mutexes <= 64) {
            return Err(InitError::NumBodyMutexes);
        }
        let bodies = BodyManager::new(settings.max_bodies, num_body_mutexes, settings.broad_phase_layer_interface);
        let contacts = ContactConstraintManager::new(settings.max_body_pairs, settings.max_contact_constraints);
        Ok(Self {
            shared: Arc::new(SystemShared {
                broad_phase: Box::new(BroadPhaseQuadTree::new(&bodies)),
                constraints: ConstraintManager::new(bodies.lock_context()),
                islands: IslandBuilder::new(settings.max_bodies, contacts.get_max_constraints()),
                bodies,
                contacts,
                object_vs_broad_phase_layer_filter: settings.object_vs_broad_phase_layer_filter,
                object_layer_pair_filter: settings.object_layer_pair_filter,
                update_lock: Mutex::default(),
                step_listeners: Mutex::default(),
                options: RwLock::new(Options {
                    settings: PhysicsSettings::default(),
                    gravity: Vec3::new(0.0, -9.81, 0.0),
                    previous_step_delta_time: 0.0,
                    sim_shape_filter: None,
                    sim_collide_body_vs_body: Arc::new(Self::default_sim_collide_body_vs_body),
                    #[cfg(feature = "debug-renderer")]
                    debug_draw: None,
                    soft_body_contact_listener: None,
                    #[cfg(test)]
                    before_job: None,
                }),
            }),
        })
    }

    /// For a function that waits for an update. The update takes all other locks, so a thread that has one would wait
    /// forever: it panics.
    #[track_caller]
    fn check_locks(&self, function: &str) {
        let context = self.shared.bodies.lock_context();
        context.check(function);
        drop(context.lock(EPhysicsLockTypes::BroadPhaseQuery)); // The lowest one, only for its check
    }

    /// Waits for the end of an update, and blocks the next one. An update waits for the queries, so a collector must not
    /// call this: it panics.
    #[track_caller]
    fn lock_update(&self, function: &str) -> MutexGuard<'_, ()> {
        self.check_locks(function);
        self.shared.bodies.lock_context().check_query(function);
        lock(&self.shared.update_lock)
    }

    fn options(&self) -> RwLockReadGuard<'_, Options> {
        self.shared.options.read().unwrap_or_else(PoisonError::into_inner)
    }

    /// A value of the user that `change` returns is dropped without the lock.
    fn change_options<R>(&self, change: impl FnOnce(&mut Options) -> R) -> R {
        change(&mut self.shared.options.write().unwrap_or_else(PoisonError::into_inner))
    }

    /// Sets the listener for bodies that start or stop moving.
    pub fn set_body_activation_listener(&self, listener: Option<Arc<dyn BodyActivationListener>>) {
        self.shared.bodies.active_bodies().set_listener(listener);
    }

    /// The listener.
    pub fn get_body_activation_listener(&self) -> Option<Arc<dyn BodyActivationListener>> {
        self.shared.bodies.active_bodies().get_listener()
    }

    /// Sets the listener for contacts.
    pub fn set_contact_listener(&self, listener: Option<Arc<dyn ContactListener>>) {
        let mut listener = listener;
        self.shared.contacts.set_callbacks(|callbacks| std::mem::swap(&mut callbacks.listener, &mut listener));
    }

    /// The listener.
    pub fn get_contact_listener(&self) -> Option<Arc<dyn ContactListener>> {
        self.shared.contacts.get_callbacks().listener
    }

    /// Sets the listener for the contacts of soft bodies.
    pub fn set_soft_body_contact_listener(&self, listener: Option<Arc<dyn SoftBodyContactListener>>) {
        let _old = self.change_options(|options| std::mem::replace(&mut options.soft_body_contact_listener, listener));
    }

    /// The listener.
    pub fn get_soft_body_contact_listener(&self) -> Option<Arc<dyn SoftBodyContactListener>> {
        self.options().soft_body_contact_listener.clone()
    }

    /// Sets how the friction of a contact is calculated. The default is `sqrt(f1 * f2)`.
    pub fn set_combine_friction(&self, combine: CombineFunction) {
        self.shared.contacts.set_callbacks(|callbacks| callbacks.combine_friction = combine);
    }

    /// The function.
    pub fn get_combine_friction(&self) -> CombineFunction {
        self.shared.contacts.get_callbacks().combine_friction
    }

    /// Sets how the restitution of a contact is calculated. The default is `max(r1, r2)`.
    pub fn set_combine_restitution(&self, combine: CombineFunction) {
        self.shared.contacts.set_callbacks(|callbacks| callbacks.combine_restitution = combine);
    }

    /// The function.
    pub fn get_combine_restitution(&self) -> CombineFunction {
        self.shared.contacts.get_callbacks().combine_restitution
    }

    /// Sets the filter for shapes during a step.
    pub fn set_sim_shape_filter(&self, filter: Option<Arc<dyn SimShapeFilter>>) {
        let _old = self.change_options(|options| std::mem::replace(&mut options.sim_shape_filter, filter));
    }

    /// The filter.
    pub fn get_sim_shape_filter(&self) -> Option<Arc<dyn SimShapeFilter>> {
        self.options().sim_shape_filter.clone()
    }

    /// Replaces the function that finds the collisions of two bodies. It can call
    /// [`default_sim_collide_body_vs_body`](Self::default_sim_collide_body_vs_body).
    pub fn set_sim_collide_body_vs_body(&self, function: SimCollideBodyVsBody) {
        let _old = self.change_options(|options| std::mem::replace(&mut options.sim_collide_body_vs_body, function));
    }

    /// The function.
    pub fn get_sim_collide_body_vs_body(&self) -> SimCollideBodyVsBody {
        self.options().sim_collide_body_vs_body.clone()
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
            [&center_of_mass_transform1, &center_of_mass_transform2],
            settings,
            collector,
            shape_filter,
        )
    }

    /// Changes the settings of the simulation.
    pub fn set_physics_settings(&self, settings: PhysicsSettings) {
        self.change_options(|options| options.settings = settings);
    }

    /// The settings of the simulation.
    pub fn get_physics_settings(&self) -> PhysicsSettings {
        self.options().settings
    }

    /// Creates, changes and reads bodies.
    pub fn get_body_interface(&self) -> BodyInterface<'_> {
        BodyInterface::new(&self.shared.bodies, &*self.shared.broad_phase)
    }

    /// Locks bodies.
    pub fn get_body_lock_interface(&self) -> BodyLockInterface<'_> {
        self.shared.bodies.body_lock_interface()
    }

    /// Finds bodies by their bounding boxes, also during a step.
    pub fn get_broad_phase_query(&self) -> &dyn BroadPhaseQuery {
        &*self.shared.broad_phase
    }

    /// Finds collisions with the shapes of the bodies.
    pub fn get_narrow_phase_query(&self) -> NarrowPhaseQuery<'_> {
        NarrowPhaseQuery::new(&self.shared.bodies, &*self.shared.broad_phase)
    }

    /// Adds a constraint.
    ///
    /// # Panics
    /// When a constraint has the same body twice, before anything is added. C++ does not check this. Two times
    /// [`Body::fixed_to_world`] is allowed, such a constraint is never active.
    pub fn add_constraint(&self, constraint: Box<dyn Constraint>) -> ConstraintId {
        self.add_constraints(vec![constraint])[0]
    }

    /// Takes a constraint out.
    pub fn remove_constraint(&self, id: ConstraintId) -> Option<Box<dyn Constraint>> {
        self.remove_constraints(&[id]).pop()?
    }

    /// Adds constraints.
    ///
    /// # Panics
    /// When a constraint has the same body twice, before anything is added. C++ does not check this. Two times
    /// [`Body::fixed_to_world`] is allowed, such a constraint is never active.
    pub fn add_constraints(&self, constraints: Vec<Box<dyn Constraint>>) -> Vec<ConstraintId> {
        self.shared.constraints.add(constraints)
    }

    /// Takes constraints out.
    pub fn remove_constraints(&self, ids: &[ConstraintId]) -> Vec<Option<Box<dyn Constraint>>> {
        self.shared.constraints.remove(ids)
    }

    /// All constraints.
    pub fn get_constraints(&self) -> Vec<ConstraintId> {
        self.shared.constraints.get_constraints()
    }

    /// Reads or changes a constraint, `None` when it does not exist. The constraints are locked during the call.
    pub fn with_constraint<R>(&self, id: ConstraintId, f: impl FnOnce(&mut dyn Constraint) -> R) -> Option<R> {
        let constraints = self.shared.constraints.lock_all();
        // `f` must not lock
        let _step_scope = self.shared.bodies.lock_context().enter_step();
        constraints.with_constraint(id, f)
    }

    /// As [`with_constraint`](Self::with_constraint) for a constraint of the class `C`, `None` when it has another class.
    pub fn with_constraint_as<C: Constraint, R>(&self, id: ConstraintId, f: impl FnOnce(&mut C) -> R) -> Option<R> {
        self.with_constraint(id, |constraint| (constraint as &mut dyn Any).downcast_mut().map(f))?
    }

    /// As [`with_constraint_as`](Self::with_constraint_as), also with body 1 and 2 for the functions that need their
    /// position, `None` when one does not exist. The bodies are locked for reading during the call.
    pub fn with_constraint_and_bodies<C: TwoBodyConstraint, R>(
        &self,
        id: ConstraintId,
        f: impl FnOnce(&mut C, BodyRef, BodyRef) -> R,
    ) -> Option<R> {
        // The bodies of a constraint never change, and they must be locked before the constraints
        let ids = self.with_constraint_as(id, |constraint: &mut C| [constraint.get_body1(), constraint.get_body2()])?;
        let bodies = self.get_body_lock_interface().read_multi_for("PhysicsSystem::with_constraint_and_bodies", &ids);
        let body = |i: usize| if ids[i].is_invalid() { Some(Body::fixed_to_world()) } else { bodies.body(i) };
        let (body1, body2) = (body(0)?, body(1)?);
        self.with_constraint_as(id, |constraint| f(constraint, body1, body2))
    }

    /// Makes queries faster after many bodies were added. Do not call it in each update.
    pub fn optimize_broad_phase(&self) -> Result<(), OutOfNodes> {
        let _update = self.lock_update("PhysicsSystem::optimize_broad_phase");
        self.shared.broad_phase.optimize()
    }

    /// As [`optimize_broad_phase`](Self::optimize_broad_phase), but only for the broad phase layers with a change since the
    /// last call, so it is cheap enough for each update. The new trees do not depend on the past: a simulation that
    /// [`restore_state`](Self::restore_state) made finds the bodies in the same order as the one that was saved. Not in C++.
    pub fn optimize_changed_broad_phase(&self) -> Result<(), OutOfNodes> {
        let _update = self.lock_update("PhysicsSystem::optimize_changed_broad_phase");
        self.shared.broad_phase.optimize_changed()
    }

    /// Adds a listener for the start of a step.
    pub fn add_step_listener(&self, listener: Arc<dyn PhysicsStepListener>) {
        self.check_locks("PhysicsSystem::add_step_listener");
        let mut listeners = lock(&self.shared.step_listeners);
        debug_assert!(!listeners.iter().any(|l| std::ptr::addr_eq(Arc::as_ptr(l), Arc::as_ptr(&listener))));
        listeners.push(listener);
    }

    /// Removes a listener. The last one takes its place.
    pub fn remove_step_listener(&self, listener: &Arc<dyn PhysicsStepListener>) {
        self.check_locks("PhysicsSystem::remove_step_listener");
        let mut listeners = lock(&self.shared.step_listeners);
        // Not `Arc::ptr_eq`, which also compares the function tables: a type can have several
        let i = listeners.iter().position(|l| std::ptr::addr_eq(Arc::as_ptr(l), Arc::as_ptr(listener)));
        debug_assert!(i.is_some(), "the listener was not added");
        let _old = i.map(|i| listeners.swap_remove(i));
        drop(listeners);
    }

    /// Changes the gravity.
    pub fn set_gravity(&self, gravity: Vec3) {
        self.change_options(|options| options.gravity = gravity);
    }

    /// The gravity.
    pub fn get_gravity(&self) -> Vec3 {
        self.options().gravity
    }

    /// See [`PhysicsSystemSettings::broad_phase_layer_interface`].
    pub fn get_broad_phase_layer_interface(&self) -> &Arc<dyn BroadPhaseLayerInterface> {
        self.shared.bodies.get_broad_phase_layer_interface()
    }

    /// See [`PhysicsSystemSettings::object_vs_broad_phase_layer_filter`].
    pub fn get_object_vs_broad_phase_layer_filter(&self) -> &Arc<dyn ObjectVsBroadPhaseLayerFilter> {
        &self.shared.object_vs_broad_phase_layer_filter
    }

    /// See [`PhysicsSystemSettings::object_layer_pair_filter`].
    pub fn get_object_layer_pair_filter(&self) -> &Arc<dyn ObjectLayerPairFilter> {
        &self.shared.object_layer_pair_filter
    }

    /// Selects what collides with a layer.
    pub fn get_default_broad_phase_layer_filter(&self, layer: ObjectLayer) -> DefaultBroadPhaseLayerFilter<'_> {
        DefaultBroadPhaseLayerFilter {
            object_vs_broad_phase_layer_filter: &*self.shared.object_vs_broad_phase_layer_filter,
            layer,
        }
    }

    /// Selects what collides with a layer.
    pub fn get_default_layer_filter(&self, layer: ObjectLayer) -> DefaultObjectLayerFilter<'_> {
        DefaultObjectLayerFilter { object_layer_pair_filter: &*self.shared.object_layer_pair_filter, layer }
    }

    /// The number of bodies.
    pub fn get_num_bodies(&self) -> u32 {
        self.shared.bodies.get_num_bodies()
    }

    /// The number of bodies that move.
    pub fn get_num_active_bodies(&self, body_type: EBodyType) -> u32 {
        self.shared.bodies.active_bodies().len(body_type)
    }

    /// The maximum number of bodies.
    pub fn get_max_bodies(&self) -> u32 {
        self.shared.bodies.get_max_bodies()
    }

    /// The number of bodies of each kind. It is slow.
    pub fn get_body_stats(&self) -> BodyStats {
        self.shared.bodies.get_body_stats()
    }

    /// All bodies.
    pub fn get_bodies(&self) -> Vec<BodyID> {
        self.shared.bodies.get_body_ids()
    }

    /// The bodies that move, in any order.
    pub fn get_active_bodies(&self, body_type: EBodyType) -> Vec<BodyID> {
        self.shared.bodies.active_bodies().get_active_bodies(body_type)
    }

    /// If the bodies had a contact in the last step. Contacts of sensors count too.
    pub fn were_bodies_in_contact(&self, id1: BodyID, id2: BodyID) -> bool {
        self.shared.contacts.were_bodies_in_contact(id1, id2)
    }

    /// The bounding box of all bodies.
    pub fn get_bounds(&self) -> AABox {
        self.shared.broad_phase.get_bounds()
    }
}
