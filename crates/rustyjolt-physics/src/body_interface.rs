// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables, dead_code)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Mat44, Quat, RMat44, RVec3, Vec3};

/// Creates, changes and reads bodies by their ID. All functions lock, so another thread can use it at the same time.
///
/// A function ignores an ID without a body, and a getter then returns the default value of C++. In a callback of a step
/// the functions panic: use the context of the callback.
#[derive(Clone, Copy)]
pub struct BodyInterface<'a> {
    bodies: &'a BodyManager,
    broad_phase: &'a dyn BroadPhase,
}

impl<'a> BodyInterface<'a> {
    /// [`PhysicsSystem::get_body_interface`] calls it. The broad phase must be for these bodies.
    pub fn new(bodies: &'a BodyManager, broad_phase: &'a dyn BroadPhase) -> Self {
        Self { bodies, broad_phase }
    }

    /// Creates a body, which is not in the world before [`add_body`](Self::add_body).
    pub fn create_body(&self, settings: &BodyCreationSettings) -> Result<BodyID, CreateBodyError> {
        todo!()
    }

    /// As [`create_body`](Self::create_body) with an ID of the caller, for example to repeat a simulation. Do not mix
    /// the two.
    pub fn create_body_with_id(&self, id: BodyID, settings: &BodyCreationSettings) -> Result<(), CreateBodyError> {
        todo!()
    }

    /// Creates a body without a lock. Drop it to destroy it.
    pub fn create_body_without_id(&self, settings: &BodyCreationSettings) -> Result<Body, CreateBodyError> {
        todo!()
    }

    /// Gives a body an ID. `Err` returns the body when the maximum is reached.
    pub fn assign_body_id(&self, body: Body) -> Result<BodyID, Body> {
        todo!()
    }

    /// As [`assign_body_id`](Self::assign_body_id) with an ID of the caller. Also `Err` when a body has its index. C++
    /// calls it `AssignBodyID`.
    pub fn assign_custom_body_id(&self, body: Body, id: BodyID) -> Result<(), Body> {
        todo!()
    }

    /// Takes a body out, which must not be in the world.
    pub fn unassign_body_id(&self, id: BodyID) -> Option<Body> {
        todo!()
    }

    /// Takes bodies out, which must not be in the world.
    pub fn unassign_body_ids(&self, ids: &[BodyID]) -> Vec<Option<Body>> {
        todo!()
    }

    /// Destroys a body, which must not be in the world.
    pub fn destroy_body(&self, id: BodyID) {
        todo!()
    }

    /// Destroys bodies, which must not be in the world.
    pub fn destroy_bodies(&self, ids: &[BodyID]) {
        todo!()
    }

    /// Adds a body to the world. To add many use [`add_bodies_prepare`](Self::add_bodies_prepare), or the queries
    /// become slow.
    pub fn add_body(&self, id: BodyID, activation: EActivation) -> Result<(), OutOfNodes> {
        todo!()
    }

    /// Takes a body out of the world.
    pub fn remove_body(&self, id: BodyID) {
        todo!()
    }

    /// If a body is in the world.
    pub fn is_added(&self, id: BodyID) -> bool {
        todo!()
    }

    /// [`create_body`](Self::create_body) and [`add_body`](Self::add_body).
    pub fn create_and_add_body(
        &self,
        settings: &BodyCreationSettings,
        activation: EActivation,
    ) -> Result<BodyID, CreateBodyError> {
        todo!()
    }

    /// Prepares to add bodies, for example in a background thread. It sorts `ids`. Then call
    /// [`add_bodies_finalize`](Self::add_bodies_finalize) or [`add_bodies_abort`](Self::add_bodies_abort) with the same
    /// IDs, and do not change these bodies before.
    pub fn add_bodies_prepare(&self, ids: &mut [BodyID]) -> Result<AddState, OutOfNodes> {
        todo!()
    }

    /// Adds the bodies to the world. After an error none is added.
    pub fn add_bodies_finalize(
        &self,
        ids: &mut [BodyID],
        state: AddState,
        activation: EActivation,
    ) -> Result<(), OutOfNodes> {
        todo!()
    }

    /// Does not add the bodies.
    pub fn add_bodies_abort(&self, ids: &mut [BodyID], state: AddState) {
        todo!()
    }

    /// Takes bodies out of the world. It sorts `ids`.
    pub fn remove_bodies(&self, ids: &mut [BodyID]) {
        todo!()
    }

    /// Lets a body move.
    pub fn activate_body(&self, id: BodyID) {
        todo!()
    }

    /// Lets bodies move.
    pub fn activate_bodies(&self, ids: &[BodyID]) {
        todo!()
    }

    /// Lets the bodies in a box move.
    pub fn activate_bodies_in_aabox(
        &self,
        box_: &AABox,
        broad_phase_layer_filter: &dyn BroadPhaseLayerFilter,
        object_layer_filter: &dyn ObjectLayerFilter,
    ) {
        todo!()
    }

    /// Lets a body sleep.
    pub fn deactivate_body(&self, id: BodyID) {
        todo!()
    }

    /// Lets bodies sleep.
    pub fn deactivate_bodies(&self, ids: &[BodyID]) {
        todo!()
    }

    /// If a body moves.
    pub fn is_active(&self, id: BodyID) -> bool {
        todo!()
    }

    /// See [`BodyStep::reset_sleep_timer`].
    pub fn reset_sleep_timer(&self, id: BodyID) {
        todo!()
    }

    /// Creates a constraint. An invalid ID is [`Body::fixed_to_world`]. `None` when a body does not exist.
    pub fn create_constraint(
        &self,
        settings: &dyn TwoBodyConstraintSettings,
        id1: BodyID,
        id2: BodyID,
    ) -> Option<Box<dyn TwoBodyConstraint>> {
        todo!()
    }

    /// Lets the bodies of a constraint move.
    pub fn activate_constraint(&self, constraint: &dyn TwoBodyConstraint) {
        todo!()
    }

    /// The shape.
    pub fn get_shape(&self, id: BodyID) -> Option<Shape> {
        todo!()
    }

    /// Changes the shape. `update_mass_properties` calculates mass and inertia from it. When the shape has no mass, the
    /// result is `Err` and the body did not change.
    pub fn set_shape(
        &self,
        id: BodyID,
        shape: Shape,
        update_mass_properties: bool,
        activation: EActivation,
    ) -> Result<(), CreateBodyError> {
        todo!()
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
        todo!()
    }

    /// Changes the object layer.
    pub fn set_object_layer(&self, id: BodyID, layer: ObjectLayer) -> Result<(), OutOfNodes> {
        todo!()
    }

    /// The object layer.
    pub fn get_object_layer(&self, id: BodyID) -> ObjectLayer {
        todo!()
    }

    /// Moves the body at once.
    pub fn set_position_and_rotation(&self, id: BodyID, position: RVec3, rotation: Quat, activation: EActivation) {
        todo!()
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
        todo!()
    }

    /// Position and rotation.
    pub fn get_position_and_rotation(&self, id: BodyID) -> (RVec3, Quat) {
        todo!()
    }

    /// Moves the body at once.
    pub fn set_position(&self, id: BodyID, position: RVec3, activation: EActivation) {
        todo!()
    }

    /// The position of the origin of the shape.
    pub fn get_position(&self, id: BodyID) -> RVec3 {
        todo!()
    }

    /// The position of the center of mass.
    pub fn get_center_of_mass_position(&self, id: BodyID) -> RVec3 {
        todo!()
    }

    /// Rotates the body at once.
    pub fn set_rotation(&self, id: BodyID, rotation: Quat, activation: EActivation) {
        todo!()
    }

    /// The rotation.
    pub fn get_rotation(&self, id: BodyID) -> Quat {
        todo!()
    }

    /// The transform of the origin of the shape.
    pub fn get_world_transform(&self, id: BodyID) -> RMat44 {
        todo!()
    }

    /// The transform of the center of mass.
    pub fn get_center_of_mass_transform(&self, id: BodyID) -> RMat44 {
        todo!()
    }

    /// See [`BodyStep::move_kinematic`]. It activates the body.
    pub fn move_kinematic(&self, id: BodyID, target_position: RVec3, target_rotation: Quat, delta_time: f32) {
        todo!()
    }

    /// Changes both velocities. A velocity that is not 0 activates the body, also in the functions below.
    pub fn set_linear_and_angular_velocity(&self, id: BodyID, linear_velocity: Vec3, angular_velocity: Vec3) {
        todo!()
    }

    /// Both velocities.
    pub fn get_linear_and_angular_velocity(&self, id: BodyID) -> (Vec3, Vec3) {
        todo!()
    }

    /// Changes the linear velocity.
    pub fn set_linear_velocity(&self, id: BodyID, linear_velocity: Vec3) {
        todo!()
    }

    /// The linear velocity.
    pub fn get_linear_velocity(&self, id: BodyID) -> Vec3 {
        todo!()
    }

    /// Adds to the linear velocity.
    pub fn add_linear_velocity(&self, id: BodyID, linear_velocity: Vec3) {
        todo!()
    }

    /// Adds to both velocities.
    pub fn add_linear_and_angular_velocity(&self, id: BodyID, linear_velocity: Vec3, angular_velocity: Vec3) {
        todo!()
    }

    /// Changes the angular velocity.
    pub fn set_angular_velocity(&self, id: BodyID, angular_velocity: Vec3) {
        todo!()
    }

    /// The angular velocity.
    pub fn get_angular_velocity(&self, id: BodyID) -> Vec3 {
        todo!()
    }

    /// The velocity of a point in world space.
    pub fn get_point_velocity(&self, id: BodyID, point: RVec3) -> Vec3 {
        todo!()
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
        todo!()
    }

    /// See [`BodyStep::add_force`].
    pub fn add_force(&self, id: BodyID, force: Vec3, activation: EActivation) {
        todo!()
    }

    /// See [`BodyStep::add_force_at`].
    pub fn add_force_at(&self, id: BodyID, force: Vec3, point: RVec3, activation: EActivation) {
        todo!()
    }

    /// See [`BodyStep::add_torque`].
    pub fn add_torque(&self, id: BodyID, torque: Vec3, activation: EActivation) {
        todo!()
    }

    /// Adds both.
    pub fn add_force_and_torque(&self, id: BodyID, force: Vec3, torque: Vec3, activation: EActivation) {
        todo!()
    }

    /// See [`BodyStep::add_impulse`].
    pub fn add_impulse(&self, id: BodyID, impulse: Vec3) {
        todo!()
    }

    /// See [`BodyStep::add_impulse_at`].
    pub fn add_impulse_at(&self, id: BodyID, impulse: Vec3, point: RVec3) {
        todo!()
    }

    /// See [`BodyStep::add_angular_impulse`].
    pub fn add_angular_impulse(&self, id: BodyID, angular_impulse: Vec3) {
        todo!()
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
        todo!()
    }

    /// If the body is rigid or soft.
    pub fn get_body_type(&self, id: BodyID) -> EBodyType {
        todo!()
    }

    /// See [`BodyMut::set_motion_type`].
    pub fn set_motion_type(&self, id: BodyID, motion_type: EMotionType, activation: EActivation) {
        todo!()
    }

    /// How the body moves.
    pub fn get_motion_type(&self, id: BodyID) -> EMotionType {
        todo!()
    }

    /// See [`BodyRef::get_motion_quality`].
    pub fn set_motion_quality(&self, id: BodyID, motion_quality: EMotionQuality) {
        todo!()
    }

    /// See [`BodyRef::get_motion_quality`].
    pub fn get_motion_quality(&self, id: BodyID) -> EMotionQuality {
        todo!()
    }

    /// The inverse inertia in world space.
    pub fn get_inverse_inertia(&self, id: BodyID) -> Mat44 {
        todo!()
    }

    /// See [`BodyRef::get_restitution`].
    pub fn set_restitution(&self, id: BodyID, restitution: f32) {
        todo!()
    }

    /// See [`BodyRef::get_restitution`].
    pub fn get_restitution(&self, id: BodyID) -> f32 {
        todo!()
    }

    /// See [`BodyRef::get_friction`].
    pub fn set_friction(&self, id: BodyID, friction: f32) {
        todo!()
    }

    /// See [`BodyRef::get_friction`].
    pub fn get_friction(&self, id: BodyID) -> f32 {
        todo!()
    }

    /// See [`BodyRef::get_gravity_factor`].
    pub fn set_gravity_factor(&self, id: BodyID, gravity_factor: f32) {
        todo!()
    }

    /// See [`BodyRef::get_gravity_factor`].
    pub fn get_gravity_factor(&self, id: BodyID) -> f32 {
        todo!()
    }

    /// See [`BodyRef::get_max_linear_velocity`].
    pub fn set_max_linear_velocity(&self, id: BodyID, max_linear_velocity: f32) {
        todo!()
    }

    /// See [`BodyRef::get_max_linear_velocity`].
    pub fn get_max_linear_velocity(&self, id: BodyID) -> f32 {
        todo!()
    }

    /// See [`BodyRef::get_max_angular_velocity`].
    pub fn set_max_angular_velocity(&self, id: BodyID, max_angular_velocity: f32) {
        todo!()
    }

    /// See [`BodyRef::get_max_angular_velocity`].
    pub fn get_max_angular_velocity(&self, id: BodyID) -> f32 {
        todo!()
    }

    /// See [`BodyRef::get_use_manifold_reduction`].
    pub fn set_use_manifold_reduction(&self, id: BodyID, use_manifold_reduction: bool) {
        todo!()
    }

    /// See [`BodyRef::get_use_manifold_reduction`].
    pub fn get_use_manifold_reduction(&self, id: BodyID) -> bool {
        todo!()
    }

    /// See [`BodyRef::is_sensor`].
    pub fn set_is_sensor(&self, id: BodyID, is_sensor: bool) {
        todo!()
    }

    /// See [`BodyRef::is_sensor`].
    pub fn is_sensor(&self, id: BodyID) -> bool {
        todo!()
    }

    /// See [`BodyRef::get_collision_group`].
    pub fn set_collision_group(&self, id: BodyID, group: CollisionGroup) {
        todo!()
    }

    /// See [`BodyRef::get_collision_group`].
    pub fn get_collision_group(&self, id: BodyID) -> CollisionGroup {
        todo!()
    }

    /// See [`BodyRef::get_transformed_shape`].
    pub fn get_transformed_shape(&self, id: BodyID) -> TransformedShape {
        todo!()
    }

    /// See [`BodyRef::get_user_data`].
    pub fn get_user_data(&self, id: BodyID) -> u64 {
        todo!()
    }

    /// See [`BodyRef::get_user_data`].
    pub fn set_user_data(&self, id: BodyID, user_data: u64) {
        todo!()
    }

    /// The material of a part of the shape.
    pub fn get_material(&self, id: BodyID, sub_shape_id: SubShapeID) -> PhysicsMaterialRef {
        todo!()
    }

    /// Lets the next step find all contacts of the body again. Call it when a contact listener would now give another
    /// answer.
    pub fn invalidate_contact_cache(&self, id: BodyID) {
        todo!()
    }
}
