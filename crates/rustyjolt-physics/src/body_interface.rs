// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::SoftBodyCreationSettings;
use crate::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Mat44, Quat, RMat44, RVec3, Real, Vec3};

/// The default of `IsNearZero` and `IsClose` in C++.
const NEAR_ZERO: f32 = 1.0e-12;

/// Creates, changes and reads bodies by their ID. All functions lock, so another thread can use it at the same time.
///
/// A [`PhysicsStepListener`] uses [`StepListenerContext::body_interface`], a `BodyInterface<InStep>` that takes no lock
/// and has only the functions that C++ allows there. When two listeners change one body at the same time, the result
/// depends on the threads, as in C++. It has no function to move a body:
///
/// ```compile_fail
/// fn on_step(context: &rustyjolt_physics::StepListenerContext, id: rustyjolt_physics::BodyID) {
///     let position = context.body_interface().get_position(id);
///     context.body_interface().set_position(id, position, rustyjolt_physics::EActivation::Activate);
/// }
/// ```
///
/// A function ignores an ID without a body, and a getter then returns the default value of C++. In a callback of a step
/// the functions of [`Locked`] panic. They also panic in a [`BodyActivationListener`].
#[derive(Clone, Copy)]
pub struct BodyInterface<'a, A: Access = Locked> {
    bodies: &'a BodyManager,
    broad_phase: &'a dyn BroadPhase,
    access: A,
}

impl<'a> BodyInterface<'a> {
    /// [`PhysicsSystem::get_body_interface`] calls it. The broad phase must be for these bodies.
    pub fn new(bodies: &'a BodyManager, broad_phase: &'a dyn BroadPhase) -> Self {
        Self { bodies, broad_phase, access: Locked }
    }

    /// The interface of a step listener. The bodies and the broad phase must be those of the step.
    pub(crate) fn in_step(
        bodies: &'a BodyManager,
        broad_phase: &'a dyn BroadPhase,
        view: Bodies<'a>,
    ) -> BodyInterface<'a, InStep<'a>> {
        BodyInterface { bodies, broad_phase, access: InStep(view) }
    }

    fn locks(&self) -> BodyLockInterface<'a> {
        self.bodies.body_lock_interface()
    }

    /// With all of a body, so only with locks.
    fn write<R: Default>(&self, function: &str, id: BodyID, f: impl FnOnce(&mut BodyMut) -> R) -> R {
        self.locks().write_for(function, id).map_or_else(R::default, |mut lock| f(&mut lock.body()))
    }

    /// Call it when the bounding box changed.
    fn notify_aabb_changed(&self, body: &BodyMut, activation: EActivation) {
        let step = body.as_step();
        if step.is_in_broad_phase() {
            self.broad_phase.notify_bodies_aabb_changed(&mut [step.get_id()], true);
            if activation == EActivation::Activate && !step.is_static() {
                self.activate(body.as_step());
            }
        }
    }

    /// Creates a body, which is not in the world before [`add_body`](Self::add_body).
    pub fn create_body(&self, settings: &BodyCreationSettings) -> Result<BodyID, CreateBodyError> {
        self.bodies.lock_context().check("BodyInterface::create_body");
        self.bodies.add_body(self.create_body_without_id(settings)?).map_err(|_| CreateBodyError::Full)
    }

    /// As [`create_body`](Self::create_body) with an ID of the caller, for example to repeat a simulation. Do not mix
    /// the two.
    pub fn create_body_with_id(&self, id: BodyID, settings: &BodyCreationSettings) -> Result<(), CreateBodyError> {
        self.bodies.lock_context().check("BodyInterface::create_body_with_id");
        let body = self.create_body_without_id(settings)?;
        self.bodies.add_body_with_custom_id(body, id).map_err(|_| CreateBodyError::InvalidID)
    }

    /// Creates a body without a lock. Drop it to destroy it.
    pub fn create_body_without_id(&self, settings: &BodyCreationSettings) -> Result<Body, CreateBodyError> {
        Body::new(settings, &**self.bodies.get_broad_phase_layer_interface())
    }

    /// Creates a soft body, which is not in the world before [`add_body`](Self::add_body).
    pub fn create_soft_body(&self, settings: &SoftBodyCreationSettings) -> Result<BodyID, CreateBodyError> {
        self.bodies.lock_context().check("BodyInterface::create_soft_body");
        self.bodies.add_body(self.create_soft_body_without_id(settings)?).map_err(|_| CreateBodyError::Full)
    }

    /// As [`create_soft_body`](Self::create_soft_body) with an ID of the caller.
    pub fn create_soft_body_with_id(
        &self,
        id: BodyID,
        settings: &SoftBodyCreationSettings,
    ) -> Result<(), CreateBodyError> {
        self.bodies.lock_context().check("BodyInterface::create_soft_body_with_id");
        let body = self.create_soft_body_without_id(settings)?;
        self.bodies.add_body_with_custom_id(body, id).map_err(|_| CreateBodyError::InvalidID)
    }

    /// Creates a soft body without a lock. Drop it to destroy it.
    pub fn create_soft_body_without_id(&self, settings: &SoftBodyCreationSettings) -> Result<Body, CreateBodyError> {
        Body::new_soft(settings, &**self.bodies.get_broad_phase_layer_interface())
    }

    /// Gives a body an ID. `Err` returns the body when the maximum is reached.
    pub fn assign_body_id(&self, body: Body) -> Result<BodyID, Body> {
        self.bodies.lock_context().check("BodyInterface::assign_body_id");
        self.bodies.add_body(body)
    }

    /// As [`assign_body_id`](Self::assign_body_id) with an ID of the caller. Also `Err` when a body has its index. C++
    /// calls it `AssignBodyID`.
    pub fn assign_custom_body_id(&self, body: Body, id: BodyID) -> Result<(), Body> {
        self.bodies.lock_context().check("BodyInterface::assign_custom_body_id");
        self.bodies.add_body_with_custom_id(body, id)
    }

    /// Takes a body out, which must not be in the world.
    pub fn unassign_body_id(&self, id: BodyID) -> Option<Body> {
        self.bodies.lock_context().check("BodyInterface::unassign_body_id");
        self.bodies.remove_bodies(&[id]).pop()?
    }

    /// Takes bodies out, which must not be in the world.
    pub fn unassign_body_ids(&self, ids: &[BodyID]) -> Vec<Option<Body>> {
        self.bodies.lock_context().check("BodyInterface::unassign_body_ids");
        self.bodies.remove_bodies(ids)
    }

    /// Destroys a body, which must not be in the world.
    pub fn destroy_body(&self, id: BodyID) {
        self.bodies.lock_context().check("BodyInterface::destroy_body");
        self.bodies.destroy_bodies(&[id]);
    }

    /// Destroys bodies, which must not be in the world.
    pub fn destroy_bodies(&self, ids: &[BodyID]) {
        self.bodies.lock_context().check("BodyInterface::destroy_bodies");
        self.bodies.destroy_bodies(ids);
    }

    /// Adds a body to the world, which must not be in it. To add many use [`add_bodies_prepare`](Self::add_bodies_prepare), or the queries
    /// become slow.
    pub fn add_body(&self, id: BodyID, activation: EActivation) -> Result<(), OutOfNodes> {
        let Some(mut lock) = self.locks().write_for("BodyInterface::add_body", id) else { return Ok(()) };
        let is_added = lock.body().as_ref().is_in_broad_phase();
        debug_assert!(!is_added, "{id:?} is already in the world");
        if is_added {
            return Ok(());
        }
        let state = self.broad_phase.add_bodies_prepare(&mut [id])?;
        self.broad_phase.add_bodies_finalize(&mut [id], state)?;
        let body = lock.body();
        if activation == EActivation::Activate && !body.as_ref().is_static() {
            self.bodies.activate_bodies([body.as_step()]);
        }
        Ok(())
    }

    /// Takes a body out of the world.
    pub fn remove_body(&self, id: BodyID) {
        self.write("BodyInterface::remove_body", id, |body| {
            let body = body.as_step();
            if body.is_in_broad_phase() {
                if body.is_active() {
                    self.bodies.deactivate_bodies([body]);
                }
                self.broad_phase.remove_bodies(&mut [id]);
            }
        });
    }

    /// [`create_soft_body`](Self::create_soft_body) and [`add_body`](Self::add_body).
    pub fn create_and_add_soft_body(
        &self,
        settings: &SoftBodyCreationSettings,
        activation: EActivation,
    ) -> Result<BodyID, CreateBodyError> {
        self.bodies.lock_context().check("BodyInterface::create_and_add_soft_body");
        let id = self.create_soft_body(settings)?;
        if self.add_body(id, activation).is_err() {
            self.destroy_body(id);
            return Err(CreateBodyError::OutOfNodes);
        }
        Ok(id)
    }

    /// [`create_body`](Self::create_body) and [`add_body`](Self::add_body).
    pub fn create_and_add_body(
        &self,
        settings: &BodyCreationSettings,
        activation: EActivation,
    ) -> Result<BodyID, CreateBodyError> {
        self.bodies.lock_context().check("BodyInterface::create_and_add_body");
        let id = self.create_body(settings)?;
        if self.add_body(id, activation).is_err() {
            self.destroy_body(id);
            return Err(CreateBodyError::OutOfNodes);
        }
        Ok(id)
    }

    /// Prepares to add bodies, for example in a background thread. It sorts `ids`. Then call
    /// [`add_bodies_finalize`](Self::add_bodies_finalize) or [`add_bodies_abort`](Self::add_bodies_abort) with the same
    /// IDs, and do not change these bodies before. All bodies must exist and not be in the world.
    pub fn add_bodies_prepare(&self, ids: &mut [BodyID]) -> Result<AddState, OutOfNodes> {
        self.broad_phase.add_bodies_prepare(ids)
    }

    /// Adds the bodies to the world. After an error none is added.
    pub fn add_bodies_finalize(
        &self,
        ids: &mut [BodyID],
        state: AddState,
        activation: EActivation,
    ) -> Result<(), OutOfNodes> {
        let lock = self.locks().write_multi_for("BodyInterface::add_bodies_finalize", ids);
        debug_assert_eq!(lock.steps().count(), ids.len(), "a body does not exist");
        self.broad_phase.add_bodies_finalize(ids, state)?;
        if activation == EActivation::Activate {
            self.bodies.activate_bodies(lock.steps());
        }
        Ok(())
    }

    /// Does not add the bodies.
    pub fn add_bodies_abort(&self, ids: &mut [BodyID], state: AddState) {
        self.broad_phase.add_bodies_abort(ids, state);
    }

    /// Takes bodies out of the world. Each ID must be there only once.
    pub fn remove_bodies(&self, ids: &mut [BodyID]) {
        let lock = self.locks().write_multi_for("BodyInterface::remove_bodies", ids);
        let in_world = || lock.steps().filter(|body| body.is_in_broad_phase());
        let mut ids: Vec<_> = in_world().map(|body| body.get_id()).collect();
        self.bodies.deactivate_bodies(in_world());
        self.broad_phase.remove_bodies(&mut ids);
    }

    /// Lets a body sleep.
    pub fn deactivate_body(&self, id: BodyID) {
        self.write("BodyInterface::deactivate_body", id, |body| {
            if body.as_ref().is_active() {
                self.bodies.deactivate_bodies([body.as_step()]);
            }
        });
    }

    /// Lets bodies sleep.
    pub fn deactivate_bodies(&self, ids: &[BodyID]) {
        self.bodies.deactivate_bodies(self.locks().write_multi_for("BodyInterface::deactivate_bodies", ids).steps());
    }

    /// Changes the shape. `update_mass_properties` calculates mass and inertia from it. When the shape has no mass, the
    /// result is `Err` and the body did not change. A soft body keeps its shape.
    pub fn set_shape(
        &self,
        id: BodyID,
        shape: Shape,
        update_mass_properties: bool,
        activation: EActivation,
    ) -> Result<(), CreateBodyError> {
        self.locks().write_for("BodyInterface::set_shape", id).map_or(Ok(()), |mut lock| {
            let mut body = lock.body();
            if body.as_ref().is_soft_body() || body.as_ref().get_shape().ptr_eq(&shape) {
                return Ok(());
            }
            body.set_shape_internal(shape, update_mass_properties)?;
            self.bodies.invalidate_contact_cache_for_body(body.as_step());
            self.notify_aabb_changed(&body, activation);
            Ok(())
        })
    }

    /// Call it after a change in a mutable compound shape. When the shape has no mass, the body keeps the old mass and the
    /// result is `Err`.
    pub fn notify_shape_changed(
        &self,
        id: BodyID,
        previous_center_of_mass: Vec3,
        update_mass_properties: bool,
        activation: EActivation,
    ) -> Result<(), CreateBodyError> {
        self.locks().write_for("BodyInterface::notify_shape_changed", id).map_or(Ok(()), |mut lock| {
            let mut body = lock.body();
            // Also after an error the center of mass has moved
            let result = body.update_center_of_mass_internal(previous_center_of_mass, update_mass_properties);
            body.as_step().calculate_world_space_bounds_internal();
            self.bodies.invalidate_contact_cache_for_body(body.as_step());
            self.notify_aabb_changed(&body, activation);
            result
        })
    }

    /// Moves the body at once.
    pub fn set_position_and_rotation(&self, id: BodyID, position: RVec3, rotation: Quat, activation: EActivation) {
        self.write("BodyInterface::set_position_and_rotation", id, |body| {
            body.set_position_and_rotation_internal(position, rotation, true);
            self.notify_aabb_changed(body, activation);
        });
    }

    /// As [`set_position_and_rotation`](Self::set_position_and_rotation), but nothing happens for a very small
    /// difference.
    pub fn set_position_and_rotation_when_changed(
        &self,
        id: BodyID,
        position: RVec3,
        rotation: Quat,
        activation: EActivation,
    ) {
        // The defaults of C++ for `Vec3` and `DVec3`
        let max_dist_sq: Real = if cfg!(feature = "double-precision") { 1.0e-24 } else { 1.0e-12 };
        self.write("BodyInterface::set_position_and_rotation_when_changed", id, |body| {
            let (old_position, old_rotation) = (body.as_ref().get_position(), body.as_ref().get_rotation());
            if !old_position.is_close(position, max_dist_sq) || !old_rotation.is_close(rotation, NEAR_ZERO) {
                body.set_position_and_rotation_internal(position, rotation, true);
                self.notify_aabb_changed(body, activation);
            }
        });
    }

    /// Moves the body at once.
    pub fn set_position(&self, id: BodyID, position: RVec3, activation: EActivation) {
        self.write("BodyInterface::set_position", id, |body| {
            let rotation = body.as_ref().get_rotation();
            body.set_position_and_rotation_internal(position, rotation, true);
            self.notify_aabb_changed(body, activation);
        });
    }

    /// Rotates the body at once.
    pub fn set_rotation(&self, id: BodyID, rotation: Quat, activation: EActivation) {
        self.write("BodyInterface::set_rotation", id, |body| {
            let position = body.as_ref().get_position();
            body.set_position_and_rotation_internal(position, rotation, true);
            self.notify_aabb_changed(body, activation);
        });
    }

    /// Moves the body at once and changes its velocities.
    pub fn set_position_rotation_and_velocity(
        &self,
        id: BodyID,
        position: RVec3,
        rotation: Quat,
        linear_velocity: Vec3,
        angular_velocity: Vec3,
    ) {
        self.write("BodyInterface::set_position_rotation_and_velocity", id, |body| {
            body.set_position_and_rotation_internal(position, rotation, true);
            self.notify_aabb_changed(body, EActivation::DontActivate);
            if !body.as_ref().is_static() {
                body.as_step().set_linear_velocity_clamped(linear_velocity);
                body.as_step().set_angular_velocity_clamped(angular_velocity);
                self.activate_moving(body.as_step(), &[linear_velocity, angular_velocity]);
            }
        });
    }

    /// See [`BodyRef::get_motion_quality`]. Not in a step listener: the step has the list of active bodies, and C++
    /// asserts when the quality changes there.
    pub fn set_motion_quality(&self, id: BodyID, motion_quality: EMotionQuality) {
        self.write("BodyInterface::set_motion_quality", id, |_| {
            self.bodies.active_bodies().set_motion_quality(self.bodies.arrays(), id, motion_quality);
        });
    }
}

impl<A: Access> BodyInterface<'_, A> {
    /// `function` is the name for the message when this would be a deadlock.
    pub(crate) fn read<R>(&self, function: &str, id: BodyID, default: R, f: impl FnOnce(BodyRef) -> R) -> R {
        self.access.read(self.bodies, function, id, default, f)
    }

    /// Reads several bodies, all locked at the same time.
    pub(crate) fn read_multi(&self, function: &str, ids: &[BodyID], f: impl FnMut(usize, Option<BodyRef>)) {
        self.access.read_multi(self.bodies, function, ids, f);
    }

    pub(crate) fn set_collision_groups(
        &self,
        function: &str,
        ids: &[BodyID],
        f: impl Fn(&CollisionGroup) -> CollisionGroup,
    ) {
        self.access.set_collision_groups(self.bodies, function, ids, f);
    }

    fn write_step<R: Default>(&self, function: &str, id: BodyID, f: impl FnOnce(BodyStep) -> R) -> R {
        self.access.write(self.bodies, function, id, f)
    }

    /// Without a lock of the list when the body is active. C++ calls it `ActivateBodyInternal`.
    fn activate(&self, body: BodyStep) {
        if body.is_active() { body.reset_sleep_timer() } else { self.access.activate(self.bodies, body) }
    }

    /// Activates a body in the world that got one of these velocities. The sleep timer of an active body does not change.
    fn activate_moving(&self, body: BodyStep, velocities: &[Vec3]) {
        if !body.is_active() && velocities.iter().any(|v| !v.is_near_zero(NEAR_ZERO)) {
            self.access.activate(self.bodies, body);
        }
    }

    /// For the functions that add a force.
    fn force(&self, function: &str, id: BodyID, activation: EActivation, f: impl FnOnce(BodyStep)) {
        self.write_step(function, id, |body| {
            let activate = activation == EActivation::Activate;
            if body.is_dynamic() && (activate || body.is_active()) {
                f(body);
                if activate {
                    self.activate(body);
                }
            }
        });
    }

    /// For the functions that add an impulse.
    fn impulse(&self, function: &str, id: BodyID, f: impl FnOnce(BodyStep)) {
        self.write_step(function, id, |body| {
            if body.is_dynamic() {
                f(body);
                if !body.is_active() {
                    self.access.activate(self.bodies, body);
                }
            }
        });
    }

    /// For the functions that change a velocity. `f` returns the velocities that can activate the body.
    fn velocity<const N: usize>(&self, function: &str, id: BodyID, f: impl FnOnce(BodyStep) -> [Vec3; N]) {
        self.write_step(function, id, |body| {
            if !body.is_static() {
                let velocities = f(body);
                self.activate_moving(body, &velocities);
            }
        });
    }

    /// If a body is in the world.
    pub fn is_added(&self, id: BodyID) -> bool {
        self.read("BodyInterface::is_added", id, false, |body| body.is_in_broad_phase())
    }

    /// Lets a body move.
    pub fn activate_body(&self, id: BodyID) {
        self.write_step("BodyInterface::activate_body", id, |body| self.activate(body));
    }

    /// Lets bodies move.
    pub fn activate_bodies(&self, ids: &[BodyID]) {
        self.access.activate_ids(self.bodies, "BodyInterface::activate_bodies", ids);
    }

    /// Lets the bodies in a box move.
    pub fn activate_bodies_in_aabox(
        &self,
        box_: &AABox,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        self.access.check(self.bodies, "BodyInterface::activate_bodies_in_aabox");
        let mut hits = AllHitCollisionCollector::<BodyID, CollisionCollectorTraitsCollideShape>::default();
        self.broad_phase.collide_aabox(box_, &mut hits, broad_phase_layer_filter, object_layer_filter);
        self.activate_bodies(&hits.hits);
    }

    /// If a body moves.
    pub fn is_active(&self, id: BodyID) -> bool {
        self.read("BodyInterface::is_active", id, false, |body| body.is_active())
    }

    /// See [`BodyStep::reset_sleep_timer`].
    pub fn reset_sleep_timer(&self, id: BodyID) {
        self.write_step("BodyInterface::reset_sleep_timer", id, |body| body.reset_sleep_timer());
    }

    /// Lets the bodies of a constraint move, for example after a change of its motor. Call it after
    /// [`PhysicsSystem::with_constraint`] with the bodies of the constraint, because it panics inside.
    pub fn activate_constraint(&self, body1: BodyID, body2: BodyID) {
        self.access.activate_ids(self.bodies, "BodyInterface::activate_constraint", &[body1, body2]);
    }

    /// The shape.
    pub fn get_shape(&self, id: BodyID) -> Option<Shape> {
        self.read("BodyInterface::get_shape", id, None, |body| Some(body.get_shape().clone()))
    }

    /// Changes the object layer. After an error the body is not in the world.
    ///
    /// # Panics
    /// In a step listener, when a body in the world goes to another broad phase layer: C++ waits for ever there.
    pub fn set_object_layer(&self, id: BodyID, layer: ObjectLayer) -> Result<(), OutOfNodes> {
        let result = self.write_step("BodyInterface::set_object_layer", id, |body| {
            Some({
                // To update the broad phase is slow
                if body.get_object_layer() == layer {
                    return Some(Ok(()));
                }
                let layers = &**self.bodies.get_broad_phase_layer_interface();
                if body.is_in_broad_phase() {
                    self.access.check_broad_phase_layer(*body, layers.get_broad_phase_layer(layer));
                }
                body.set_object_layer_internal(layer, layers);
                if !body.is_in_broad_phase() {
                    return Some(Ok(()));
                }
                let result = self.broad_phase.notify_bodies_layer_changed(&mut [id]);
                if result.is_err() && body.is_active() {
                    self.access.deactivate(self.bodies, body);
                }
                result
            })
        });
        result.unwrap_or(Ok(()))
    }

    /// The object layer.
    pub fn get_object_layer(&self, id: BodyID) -> ObjectLayer {
        self.read("BodyInterface::get_object_layer", id, OBJECT_LAYER_INVALID, |body| body.get_object_layer())
    }

    /// Position and rotation.
    pub fn get_position_and_rotation(&self, id: BodyID) -> (RVec3, Quat) {
        let default = (RVec3::zero(), Quat::identity());
        self.read("BodyInterface::get_position_and_rotation", id, default, |body| {
            (body.get_position(), body.get_rotation())
        })
    }

    /// The position of the origin of the shape.
    pub fn get_position(&self, id: BodyID) -> RVec3 {
        self.read("BodyInterface::get_position", id, RVec3::zero(), |body| body.get_position())
    }

    /// The position of the center of mass.
    pub fn get_center_of_mass_position(&self, id: BodyID) -> RVec3 {
        self.read("BodyInterface::get_center_of_mass_position", id, RVec3::zero(), |body| {
            body.get_center_of_mass_position()
        })
    }

    /// The rotation.
    pub fn get_rotation(&self, id: BodyID) -> Quat {
        self.read("BodyInterface::get_rotation", id, Quat::identity(), |body| body.get_rotation())
    }

    /// The transform of the origin of the shape.
    pub fn get_world_transform(&self, id: BodyID) -> RMat44 {
        self.read("BodyInterface::get_world_transform", id, RMat44::identity(), |body| body.get_world_transform())
    }

    /// The transform of the center of mass.
    pub fn get_center_of_mass_transform(&self, id: BodyID) -> RMat44 {
        self.read("BodyInterface::get_center_of_mass_transform", id, RMat44::identity(), |body| {
            body.get_center_of_mass_transform()
        })
    }

    /// See [`BodyStep::move_kinematic`]. It activates the body.
    pub fn move_kinematic(&self, id: BodyID, target_position: RVec3, target_rotation: Quat, delta_time: f32) {
        self.write_step("BodyInterface::move_kinematic", id, |body| {
            body.move_kinematic(target_position, target_rotation, delta_time);
            self.activate_moving(body, &[body.get_linear_velocity(), body.get_angular_velocity()]);
        });
    }

    /// Changes both velocities. A velocity that is not 0 activates the body, also in the functions below.
    pub fn set_linear_and_angular_velocity(&self, id: BodyID, linear_velocity: Vec3, angular_velocity: Vec3) {
        self.velocity("BodyInterface::set_linear_and_angular_velocity", id, |body| {
            body.set_linear_velocity_clamped(linear_velocity);
            body.set_angular_velocity_clamped(angular_velocity);
            [linear_velocity, angular_velocity]
        });
    }

    /// Both velocities.
    pub fn get_linear_and_angular_velocity(&self, id: BodyID) -> (Vec3, Vec3) {
        self.read("BodyInterface::get_linear_and_angular_velocity", id, (Vec3::zero(), Vec3::zero()), |body| {
            (body.get_linear_velocity(), body.get_angular_velocity())
        })
    }

    /// Changes the linear velocity.
    pub fn set_linear_velocity(&self, id: BodyID, linear_velocity: Vec3) {
        self.velocity("BodyInterface::set_linear_velocity", id, |body| {
            body.set_linear_velocity_clamped(linear_velocity);
            [linear_velocity]
        });
    }

    /// The linear velocity.
    pub fn get_linear_velocity(&self, id: BodyID) -> Vec3 {
        self.read("BodyInterface::get_linear_velocity", id, Vec3::zero(), |body| body.get_linear_velocity())
    }

    /// Adds to the linear velocity.
    pub fn add_linear_velocity(&self, id: BodyID, linear_velocity: Vec3) {
        self.velocity("BodyInterface::add_linear_velocity", id, |body| {
            body.set_linear_velocity_clamped(body.get_linear_velocity() + linear_velocity);
            [body.get_linear_velocity()]
        });
    }

    /// Adds to both velocities.
    pub fn add_linear_and_angular_velocity(&self, id: BodyID, linear_velocity: Vec3, angular_velocity: Vec3) {
        self.velocity("BodyInterface::add_linear_and_angular_velocity", id, |body| {
            body.set_linear_velocity_clamped(body.get_linear_velocity() + linear_velocity);
            body.set_angular_velocity_clamped(body.get_angular_velocity() + angular_velocity);
            [body.get_linear_velocity(), body.get_angular_velocity()]
        });
    }

    /// Changes the angular velocity.
    pub fn set_angular_velocity(&self, id: BodyID, angular_velocity: Vec3) {
        self.velocity("BodyInterface::set_angular_velocity", id, |body| {
            body.set_angular_velocity_clamped(angular_velocity);
            [angular_velocity]
        });
    }

    /// The angular velocity.
    pub fn get_angular_velocity(&self, id: BodyID) -> Vec3 {
        self.read("BodyInterface::get_angular_velocity", id, Vec3::zero(), |body| body.get_angular_velocity())
    }

    /// The velocity of a point in world space.
    pub fn get_point_velocity(&self, id: BodyID, point: RVec3) -> Vec3 {
        self.read("BodyInterface::get_point_velocity", id, Vec3::zero(), |body| body.get_point_velocity(point))
    }

    /// See [`BodyStep::add_force`].
    pub fn add_force(&self, id: BodyID, force: Vec3, activation: EActivation) {
        self.force("BodyInterface::add_force", id, activation, |body| body.add_force(force));
    }

    /// See [`BodyStep::add_force_at`].
    pub fn add_force_at(&self, id: BodyID, force: Vec3, point: RVec3, activation: EActivation) {
        self.force("BodyInterface::add_force_at", id, activation, |body| body.add_force_at(force, point));
    }

    /// See [`BodyStep::add_torque`].
    pub fn add_torque(&self, id: BodyID, torque: Vec3, activation: EActivation) {
        self.force("BodyInterface::add_torque", id, activation, |body| body.add_torque(torque));
    }

    /// Adds both.
    pub fn add_force_and_torque(&self, id: BodyID, force: Vec3, torque: Vec3, activation: EActivation) {
        self.force("BodyInterface::add_force_and_torque", id, activation, |body| {
            body.add_force(force);
            body.add_torque(torque);
        });
    }

    /// See [`BodyStep::add_impulse`].
    pub fn add_impulse(&self, id: BodyID, impulse: Vec3) {
        self.impulse("BodyInterface::add_impulse", id, |body| body.add_impulse(impulse));
    }

    /// See [`BodyStep::add_impulse_at`].
    pub fn add_impulse_at(&self, id: BodyID, impulse: Vec3, point: RVec3) {
        self.impulse("BodyInterface::add_impulse_at", id, |body| body.add_impulse_at(impulse, point));
    }

    /// See [`BodyStep::add_angular_impulse`].
    pub fn add_angular_impulse(&self, id: BodyID, angular_impulse: Vec3) {
        self.impulse("BodyInterface::add_angular_impulse", id, |body| body.add_angular_impulse(angular_impulse));
    }

    /// See [`BodyStep::apply_buoyancy_impulse`].
    pub fn apply_buoyancy_impulse(
        &self,
        id: BodyID,
        surface_position: RVec3,
        surface_normal: Vec3,
        buoyancy: f32,
        linear_drag: f32,
        angular_drag: f32,
        fluid_velocity: Vec3,
        gravity: Vec3,
        delta_time: f32,
    ) -> bool {
        self.write_step("BodyInterface::apply_buoyancy_impulse", id, |body| {
            let is_applied = body.is_dynamic()
                && body.apply_buoyancy_impulse(
                    surface_position,
                    surface_normal,
                    buoyancy,
                    linear_drag,
                    angular_drag,
                    fluid_velocity,
                    gravity,
                    delta_time,
                );
            if is_applied {
                self.activate(body);
            }
            is_applied
        })
    }

    /// If the body is rigid or soft.
    pub fn get_body_type(&self, id: BodyID) -> EBodyType {
        self.read("BodyInterface::get_body_type", id, EBodyType::RigidBody, |body| body.get_body_type())
    }

    /// See [`BodyMut::set_motion_type`].
    ///
    /// # Panics
    /// In a step listener, when an active body becomes static: it would deactivate, and C++ asserts.
    pub fn set_motion_type(&self, id: BodyID, motion_type: EMotionType, activation: EActivation) {
        self.write_step("BodyInterface::set_motion_type", id, |body| {
            if body.is_active() && motion_type == EMotionType::Static {
                self.access.deactivate(self.bodies, body);
            }
            body.set_motion_type_internal(motion_type);
            let activate = motion_type != EMotionType::Static && activation == EActivation::Activate;
            if activate && body.is_in_broad_phase() {
                self.activate(body);
            }
        });
    }

    /// How the body moves.
    pub fn get_motion_type(&self, id: BodyID) -> EMotionType {
        self.read("BodyInterface::get_motion_type", id, EMotionType::Static, |body| body.get_motion_type())
    }

    /// See [`BodyRef::get_motion_quality`].
    pub fn get_motion_quality(&self, id: BodyID) -> EMotionQuality {
        self.read("BodyInterface::get_motion_quality", id, EMotionQuality::Discrete, |body| {
            if body.is_static() { EMotionQuality::Discrete } else { body.get_motion_quality() }
        })
    }

    /// The inverse inertia in world space.
    pub fn get_inverse_inertia(&self, id: BodyID) -> Mat44 {
        self.read("BodyInterface::get_inverse_inertia", id, Mat44::identity(), |body| body.get_inverse_inertia())
    }

    /// See [`BodyRef::get_restitution`].
    pub fn set_restitution(&self, id: BodyID, restitution: f32) {
        self.write_step("BodyInterface::set_restitution", id, |body| body.set_restitution(restitution));
    }

    /// See [`BodyRef::get_restitution`].
    pub fn get_restitution(&self, id: BodyID) -> f32 {
        self.read("BodyInterface::get_restitution", id, 0.0, |body| body.get_restitution())
    }

    /// See [`BodyRef::get_friction`].
    pub fn set_friction(&self, id: BodyID, friction: f32) {
        self.write_step("BodyInterface::set_friction", id, |body| body.set_friction(friction));
    }

    /// See [`BodyRef::get_friction`].
    pub fn get_friction(&self, id: BodyID) -> f32 {
        self.read("BodyInterface::get_friction", id, 0.0, |body| body.get_friction())
    }

    /// See [`BodyRef::get_gravity_factor`].
    pub fn set_gravity_factor(&self, id: BodyID, gravity_factor: f32) {
        self.write_step("BodyInterface::set_gravity_factor", id, |body| {
            if body.can_be_kinematic_or_dynamic() {
                body.set_gravity_factor(gravity_factor);
            }
        });
    }

    /// See [`BodyRef::get_gravity_factor`].
    pub fn get_gravity_factor(&self, id: BodyID) -> f32 {
        let default = 1.0;
        self.read("BodyInterface::get_gravity_factor", id, default, |body| {
            if body.can_be_kinematic_or_dynamic() { body.get_gravity_factor() } else { default }
        })
    }

    /// See [`BodyRef::get_max_linear_velocity`].
    pub fn set_max_linear_velocity(&self, id: BodyID, max_linear_velocity: f32) {
        self.write_step("BodyInterface::set_max_linear_velocity", id, |body| {
            if body.can_be_kinematic_or_dynamic() {
                body.set_max_linear_velocity(max_linear_velocity);
            }
        });
    }

    /// See [`BodyRef::get_max_linear_velocity`].
    pub fn get_max_linear_velocity(&self, id: BodyID) -> f32 {
        let default = 500.0;
        self.read("BodyInterface::get_max_linear_velocity", id, default, |body| {
            if body.can_be_kinematic_or_dynamic() { body.get_max_linear_velocity() } else { default }
        })
    }

    /// See [`BodyRef::get_max_angular_velocity`].
    pub fn set_max_angular_velocity(&self, id: BodyID, max_angular_velocity: f32) {
        self.write_step("BodyInterface::set_max_angular_velocity", id, |body| {
            if body.can_be_kinematic_or_dynamic() {
                body.set_max_angular_velocity(max_angular_velocity);
            }
        });
    }

    /// See [`BodyRef::get_max_angular_velocity`].
    pub fn get_max_angular_velocity(&self, id: BodyID) -> f32 {
        let default = 0.25 * std::f32::consts::PI * 60.0;
        self.read("BodyInterface::get_max_angular_velocity", id, default, |body| {
            if body.can_be_kinematic_or_dynamic() { body.get_max_angular_velocity() } else { default }
        })
    }

    /// See [`BodyRef::get_use_manifold_reduction`].
    pub fn set_use_manifold_reduction(&self, id: BodyID, use_manifold_reduction: bool) {
        self.write_step("BodyInterface::set_use_manifold_reduction", id, |body| {
            if body.get_use_manifold_reduction() != use_manifold_reduction {
                body.set_use_manifold_reduction(use_manifold_reduction);
                self.bodies.invalidate_contact_cache_for_body(body);
            }
        });
    }

    /// See [`BodyRef::get_use_manifold_reduction`].
    pub fn get_use_manifold_reduction(&self, id: BodyID) -> bool {
        self.read("BodyInterface::get_use_manifold_reduction", id, true, |body| body.get_use_manifold_reduction())
    }

    /// See [`BodyRef::is_sensor`].
    pub fn set_is_sensor(&self, id: BodyID, is_sensor: bool) {
        self.write_step("BodyInterface::set_is_sensor", id, |body| body.set_is_sensor(is_sensor));
    }

    /// See [`BodyRef::is_sensor`].
    pub fn is_sensor(&self, id: BodyID) -> bool {
        self.read("BodyInterface::is_sensor", id, false, |body| body.is_sensor())
    }

    /// See [`BodyRef::get_collision_group`].
    pub fn get_collision_group(&self, id: BodyID) -> CollisionGroup {
        self.read("BodyInterface::get_collision_group", id, CollisionGroup::INVALID, |body| {
            body.get_collision_group().clone()
        })
    }

    /// See [`BodyRef::get_transformed_shape`].
    pub fn get_transformed_shape(&self, id: BodyID) -> TransformedShape {
        self.read("BodyInterface::get_transformed_shape", id, TransformedShape::default(), |body| {
            body.get_transformed_shape()
        })
    }

    /// See [`BodyRef::get_user_data`].
    pub fn get_user_data(&self, id: BodyID) -> u64 {
        self.read("BodyInterface::get_user_data", id, 0, |body| body.get_user_data())
    }

    /// See [`BodyRef::get_user_data`].
    pub fn set_user_data(&self, id: BodyID, user_data: u64) {
        self.write_step("BodyInterface::set_user_data", id, |body| body.set_user_data(user_data));
    }

    /// The material of a part of the shape.
    pub fn get_material(&self, id: BodyID, sub_shape_id: SubShapeID) -> PhysicsMaterialRef {
        let material = self
            .read("BodyInterface::get_material", id, None, |body| Some(body.get_shape().get_material(sub_shape_id)));
        material.unwrap_or_else(|| default_physics_material().clone())
    }

    /// Lets the next step find all contacts of the body again. Call it when a contact listener would now give another
    /// answer.
    pub fn invalidate_contact_cache(&self, id: BodyID) {
        self.write_step("BodyInterface::invalidate_contact_cache", id, |body| {
            self.bodies.invalidate_contact_cache_for_body(body)
        });
    }

    /// See [`BodyRef::get_collision_group`].
    pub fn set_collision_group(&self, id: BodyID, group: CollisionGroup) {
        let function = "BodyInterface::set_collision_group";
        self.access.set_collision_groups(self.bodies, function, &[id], |_| group.clone());
    }

    /// Creates a constraint. An invalid ID is [`Body::fixed_to_world`]. `None` when a body does not exist or both are the
    /// same.
    pub fn create_constraint(
        &self,
        settings: &dyn TwoBodyConstraintSettings,
        id1: BodyID,
        id2: BodyID,
    ) -> Option<Box<dyn TwoBodyConstraint>> {
        let function = "BodyInterface::create_constraint";
        self.access.read_pair(self.bodies, function, [id1, id2], |[body1, body2]| {
            if id1 == id2 {
                return None;
            }
            let body = |id: BodyID, body| if id.is_invalid() { Some(Body::fixed_to_world()) } else { body };
            Some(settings.create(body(id1, body1)?, body(id2, body2)?))
        })
    }
}
