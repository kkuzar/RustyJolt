// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file
#![allow(dead_code)] // Step 0: remove it when the callers exist

use crate::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use std::borrow::Cow;
use std::io::Result;
use std::ops::Deref;
use std::sync::OnceLock;

/// Reads a body. In C++ this is `const Body` with its `MotionProperties`.
///
/// A value of `MotionProperties` that the body does not have is a value that means nothing, and a debug build panics as
/// C++. See [`can_be_kinematic_or_dynamic`](Self::can_be_kinematic_or_dynamic).
#[derive(Clone, Copy)]
pub struct BodyRef<'a> {
    index: u32,
    arrays: &'a BodyArrays,
    cold: &'a ColdBody,
}

/// Changes what a job of the simulation or a step listener can change: velocities, forces and flags.
#[derive(Clone, Copy)]
pub struct BodyStep<'a>(BodyRef<'a>);

/// Changes everything in a body. For the functions of [`BodyRef`] and [`BodyStep`] use [`as_ref`](Self::as_ref) and
/// [`as_step`](Self::as_step).
pub struct BodyMut<'a> {
    index: u32,
    arrays: &'a BodyArrays,
    cold: &'a mut ColdBody,
}

/// A body that is not in a [`BodyManager`] and has no ID. See [`BodyInterface::create_body_without_id`].
pub struct Body(Box<(BodyArrays, ColdBody)>);

/// Why a body was not created.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CreateBodyError {
    /// The maximum number of bodies is reached. It works again after a body is destroyed.
    Full,
    /// The ID is not valid, too high, or a body has its index.
    InvalidID,
    /// The settings have no shape or the shape has an error.
    Shape(ShapeError),
    /// The mass or inertia of a body that can be dynamic is not valid.
    Mass(Cow<'static, str>),
    /// A number is infinite or not a number.
    NotFinite,
    /// The broad phase has no more nodes.
    OutOfNodes,
}

impl Body {
    /// The index of a body that is not active, or not in an island.
    pub const INACTIVE_INDEX: u32 = BodyArrays::INACTIVE_INDEX;

    /// A static body with this shape at the origin, in no layer and without friction.
    pub(crate) fn with_shape(shape: Shape) -> Self {
        let arrays = BodyArrays::new(1);
        arrays.set_layers(0, OBJECT_LAYER_INVALID, BROAD_PHASE_LAYER_INVALID);
        Self(Box::new((arrays, ColdBody::new(shape))))
    }

    /// Creates a body. C++ calls it `BodyManager::AllocateBody`.
    pub fn new(
        settings: &BodyCreationSettings,
        layer_interface: &dyn BroadPhaseLayerInterface,
    ) -> std::result::Result<Self, CreateBodyError> {
        todo!()
    }

    /// The static body for constraints to the world. C++ calls it `sFixedToWorld`.
    pub fn fixed_to_world() -> BodyRef<'static> {
        static BODY: OnceLock<Body> = OnceLock::new();
        // The PR of `EmptyShape` changes the shape
        BODY.get_or_init(|| Self::with_shape(SphereShape::default().into())).as_ref()
    }

    /// Reads the body.
    pub fn as_ref(&self) -> BodyRef<'_> {
        BodyRef { index: 0, arrays: &self.0.0, cold: &self.0.1 }
    }

    /// Changes the body.
    pub fn as_mut(&mut self) -> BodyMut<'_> {
        let (arrays, cold) = &mut *self.0;
        BodyMut { index: 0, arrays, cold }
    }

    /// The data to put into a [`BodyManager`].
    pub(crate) fn into_parts(self) -> (BodyArrays, ColdBody) {
        *self.0
    }

    /// The opposite of [`into_parts`](Self::into_parts), for a body that was at `index`. It loses its ID.
    pub(crate) fn from_parts(arrays: &BodyArrays, index: u32, cold: ColdBody) -> Self {
        todo!()
    }
}

impl<'a> BodyRef<'a> {
    pub(crate) fn new(index: u32, arrays: &'a BodyArrays, cold: &'a ColdBody) -> Self {
        Self { index, arrays, cold }
    }

    /// The index in the arrays.
    pub fn get_index(self) -> u32 {
        self.index
    }

    /// The ID, invalid for a [`Body`].
    pub fn get_id(self) -> BodyID {
        self.cold.id
    }

    /// If the body is rigid or soft.
    pub fn get_body_type(self) -> EBodyType {
        todo!()
    }

    /// If the body is rigid.
    pub fn is_rigid_body(self) -> bool {
        todo!()
    }

    /// If the body is soft.
    pub fn is_soft_body(self) -> bool {
        todo!()
    }

    /// If the simulation moves the body now. A body that is not active sleeps.
    pub fn is_active(self) -> bool {
        todo!()
    }

    /// If the body never moves.
    pub fn is_static(self) -> bool {
        todo!()
    }

    /// If only its velocity moves the body.
    pub fn is_kinematic(self) -> bool {
        todo!()
    }

    /// If forces move the body.
    pub fn is_dynamic(self) -> bool {
        todo!()
    }

    /// If the motion type can change, see [`BodyCreationSettings::allow_dynamic_or_kinematic`].
    pub fn can_be_kinematic_or_dynamic(self) -> bool {
        todo!()
    }

    /// A sensor reports contacts but does not collide.
    pub fn is_sensor(self) -> bool {
        todo!()
    }

    /// If a kinematic body also gets contacts with kinematic and static bodies.
    pub fn get_collide_kinematic_vs_non_dynamic(self) -> bool {
        todo!()
    }

    /// If contacts with similar normals are combined.
    pub fn get_use_manifold_reduction(self) -> bool {
        todo!()
    }

    /// If both bodies use manifold reduction.
    pub fn get_use_manifold_reduction_with_body(self, body2: BodyRef) -> bool {
        todo!()
    }

    /// If the gyroscopic force is applied (Dzhanibekov effect).
    pub fn get_apply_gyroscopic_force(self) -> bool {
        todo!()
    }

    /// If the slower and better removal of internal edges is used.
    pub fn get_enhanced_internal_edge_removal(self) -> bool {
        todo!()
    }

    /// If one of the bodies uses the enhanced internal edge removal.
    pub fn get_enhanced_internal_edge_removal_with_body(self, body2: BodyRef) -> bool {
        todo!()
    }

    /// How the body moves.
    pub fn get_motion_type(self) -> EMotionType {
        todo!()
    }

    /// How well collisions are found at a high velocity.
    pub fn get_motion_quality(self) -> EMotionQuality {
        todo!()
    }

    /// The broad phase layer.
    pub fn get_broad_phase_layer(self) -> BroadPhaseLayer {
        todo!()
    }

    /// The object layer.
    pub fn get_object_layer(self) -> ObjectLayer {
        todo!()
    }

    /// The collision group.
    pub fn get_collision_group(self) -> &'a CollisionGroup {
        todo!()
    }

    /// If the body can go to sleep.
    pub fn get_allow_sleeping(self) -> bool {
        todo!()
    }

    /// The friction: 0 is none, and at 1 the friction force can be as large as the normal force.
    pub fn get_friction(self) -> f32 {
        todo!()
    }

    /// The restitution: 0 is inelastic and 1 is elastic.
    pub fn get_restitution(self) -> f32 {
        todo!()
    }

    /// The velocity of the center of mass (unit: m/s).
    pub fn get_linear_velocity(self) -> Vec3 {
        todo!()
    }

    /// The angular velocity (unit: rad/s).
    pub fn get_angular_velocity(self) -> Vec3 {
        todo!()
    }

    /// The velocity of a point relative to the center of mass, in world space.
    pub fn get_point_velocity_com(self, point_relative_to_com: Vec3) -> Vec3 {
        todo!()
    }

    /// The velocity of a point in world space.
    pub fn get_point_velocity(self, point: RVec3) -> Vec3 {
        todo!()
    }

    /// The force that was added since the last update (unit: N).
    pub fn get_accumulated_force(self) -> Vec3 {
        todo!()
    }

    /// The torque that was added since the last update (unit: N m).
    pub fn get_accumulated_torque(self) -> Vec3 {
        todo!()
    }

    /// The inverse inertia in world space. The body must be dynamic.
    pub fn get_inverse_inertia(self) -> Mat44 {
        todo!()
    }

    /// The part of the shape below a surface of water.
    pub fn get_submerged_volume(self, surface_position: RVec3, surface_normal: Vec3) -> SubmergedVolume {
        todo!()
    }

    /// If the body was added to the world.
    pub fn is_in_broad_phase(self) -> bool {
        todo!()
    }

    /// If the contacts of the last step cannot be used again.
    pub fn is_collision_cache_invalid(self) -> bool {
        todo!()
    }

    /// The shape.
    pub fn get_shape(self) -> &'a Shape {
        todo!()
    }

    /// The position of the origin of the shape.
    pub fn get_position(self) -> RVec3 {
        todo!()
    }

    /// The rotation.
    pub fn get_rotation(self) -> Quat {
        todo!()
    }

    /// The transform of the origin of the shape.
    pub fn get_world_transform(self) -> RMat44 {
        todo!()
    }

    /// The position of the center of mass.
    pub fn get_center_of_mass_position(self) -> RVec3 {
        todo!()
    }

    /// The transform of the center of mass.
    pub fn get_center_of_mass_transform(self) -> RMat44 {
        todo!()
    }

    /// The inverse of [`get_center_of_mass_transform`](Self::get_center_of_mass_transform).
    pub fn get_inverse_center_of_mass_transform(self) -> RMat44 {
        todo!()
    }

    /// The bounding box in world space.
    pub fn get_world_space_bounds(self) -> AABox {
        todo!()
    }

    /// A value of the user.
    pub fn get_user_data(self) -> u64 {
        todo!()
    }

    /// The normal at a point on the surface.
    pub fn get_world_space_surface_normal(self, id: SubShapeID, position: RVec3) -> Vec3 {
        todo!()
    }

    /// The shape with the transform of the body, which can be used after the body changes.
    pub fn get_transformed_shape(self) -> TransformedShape {
        todo!()
    }

    /// The points that decide if the body can sleep: the center of mass, and one on each of the two
    /// longest axes of the bounding box.
    pub fn get_sleep_test_points(self) -> [RVec3; 3] {
        todo!()
    }

    /// The settings that create this body again.
    pub fn get_body_creation_settings(self) -> BodyCreationSettings {
        todo!()
    }

    /// The directions and axes in which the body can move.
    pub fn get_allowed_dofs(self) -> EAllowedDOFs {
        todo!()
    }

    /// The maximum linear velocity (unit: m/s).
    pub fn get_max_linear_velocity(self) -> f32 {
        todo!()
    }

    /// The maximum angular velocity (unit: rad/s).
    pub fn get_max_angular_velocity(self) -> f32 {
        todo!()
    }

    /// The linear damping: `dv/dt = -c * v`.
    pub fn get_linear_damping(self) -> f32 {
        todo!()
    }

    /// The angular damping: `dw/dt = -c * w`.
    pub fn get_angular_damping(self) -> f32 {
        todo!()
    }

    /// The factor for gravity.
    pub fn get_gravity_factor(self) -> f32 {
        todo!()
    }

    /// One divided by the mass. The body must be dynamic.
    pub fn get_inverse_mass(self) -> f32 {
        todo!()
    }

    /// As [`get_inverse_mass`](Self::get_inverse_mass), also for a body that is not dynamic.
    pub fn get_inverse_mass_unchecked(self) -> f32 {
        todo!()
    }

    /// The diagonal of the inverse inertia. The body must be dynamic.
    pub fn get_inverse_inertia_diagonal(self) -> Vec3 {
        todo!()
    }

    /// The rotation from the space of the diagonal to the space of the body.
    pub fn get_inertia_rotation(self) -> Quat {
        todo!()
    }

    /// The inverse inertia with the axes of its rotation.
    pub fn get_inertia(self) -> &'a Inertia {
        todo!()
    }

    /// The inverse inertia in the space of the body. The body must be dynamic.
    pub fn get_local_space_inverse_inertia(self) -> Mat44 {
        todo!()
    }

    /// As [`get_local_space_inverse_inertia`](Self::get_local_space_inverse_inertia), also for a body that is not dynamic.
    pub fn get_local_space_inverse_inertia_unchecked(self) -> Mat44 {
        todo!()
    }

    /// The inverse inertia for another rotation of the body.
    pub fn get_inverse_inertia_for_rotation(self, rotation: Mat44) -> Mat44 {
        todo!()
    }

    /// Multiplies `v` with the inverse inertia in world space.
    pub fn multiply_world_space_inverse_inertia_by_vector(self, body_rotation: Quat, v: Vec3) -> Vec3 {
        todo!()
    }

    /// All bits of a component are set when the body can move along that axis.
    pub fn get_linear_dofs_mask(self) -> UVec4 {
        todo!()
    }

    /// Sets the components to 0 along which the body cannot move.
    pub fn lock_translation(self, v: Vec3) -> Vec3 {
        todo!()
    }

    /// All bits of a component are set when the body can rotate around that axis.
    pub fn get_angular_dofs_mask(self) -> UVec4 {
        todo!()
    }

    /// Sets the components to 0 around which the body cannot rotate.
    pub fn lock_angular(self, v: Vec3) -> Vec3 {
        todo!()
    }

    /// The number of velocity iterations for the island of this body; 0 is the default.
    pub fn get_num_velocity_steps_override(self) -> u32 {
        todo!()
    }

    /// The number of position iterations for the island of this body; 0 is the default.
    pub fn get_num_position_steps_override(self) -> u32 {
        todo!()
    }

    /// If the pair must be tested. This body must be active. Only one order of the pair gives true.
    pub fn find_colliding_pairs_can_collide(self, body2: BodyRef) -> bool {
        todo!()
    }

    /// The place in the list of active bodies, or [`Body::INACTIVE_INDEX`].
    pub fn get_index_in_active_bodies_internal(self) -> u32 {
        todo!()
    }

    /// The island of the last step, or [`Body::INACTIVE_INDEX`].
    pub fn get_island_index_internal(self) -> u32 {
        todo!()
    }

    /// Saves what the simulation changes.
    pub fn save_state(self, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }

    /// For assertions: the bounding box belongs to the position.
    pub fn validate_cached_bounds(self) {
        todo!()
    }

    /// For assertions: a body that does not move has no velocity.
    pub fn validate_motion(self) {
        todo!()
    }
}

impl<'a> Deref for BodyStep<'a> {
    type Target = BodyRef<'a>;

    fn deref(&self) -> &BodyRef<'a> {
        &self.0
    }
}

impl<'a> BodyStep<'a> {
    pub(crate) fn new(body: BodyRef<'a>) -> Self {
        Self(body)
    }

    /// See [`BodyRef::get_allow_sleeping`]. False also resets the sleep timer.
    pub fn set_allow_sleeping(self, allow: bool) {
        todo!()
    }

    /// Lets the body stay awake for at least
    /// [`PhysicsSettings::time_before_sleep`](crate::PhysicsSettings::time_before_sleep).
    pub fn reset_sleep_timer(self) {
        todo!()
    }

    /// See [`BodyRef::get_friction`].
    pub fn set_friction(self, friction: f32) {
        todo!()
    }

    /// See [`BodyRef::get_restitution`].
    pub fn set_restitution(self, restitution: f32) {
        todo!()
    }

    /// See [`BodyRef::is_sensor`].
    pub fn set_is_sensor(self, is_sensor: bool) {
        todo!()
    }

    /// See [`BodyRef::get_collide_kinematic_vs_non_dynamic`].
    pub fn set_collide_kinematic_vs_non_dynamic(self, collide: bool) {
        todo!()
    }

    /// See [`BodyRef::get_use_manifold_reduction`].
    pub fn set_use_manifold_reduction(self, use_reduction: bool) {
        todo!()
    }

    /// See [`BodyRef::get_apply_gyroscopic_force`].
    pub fn set_apply_gyroscopic_force(self, apply: bool) {
        todo!()
    }

    /// See [`BodyRef::get_enhanced_internal_edge_removal`].
    pub fn set_enhanced_internal_edge_removal(self, apply: bool) {
        todo!()
    }

    /// See [`BodyRef::get_linear_velocity`].
    pub fn set_linear_velocity(self, velocity: Vec3) {
        todo!()
    }

    /// Sets the velocity, but at most the maximum.
    pub fn set_linear_velocity_clamped(self, velocity: Vec3) {
        todo!()
    }

    /// See [`BodyRef::get_angular_velocity`].
    pub fn set_angular_velocity(self, velocity: Vec3) {
        todo!()
    }

    /// Sets the angular velocity, but at most the maximum.
    pub fn set_angular_velocity_clamped(self, velocity: Vec3) {
        todo!()
    }

    /// Adds a force at the center of mass for the next step (unit: N).
    pub fn add_force(self, force: Vec3) {
        todo!()
    }

    /// Adds a force at a point in world space. C++ calls it `AddForce`.
    pub fn add_force_at(self, force: Vec3, position: RVec3) {
        todo!()
    }

    /// Adds a torque for the next step (unit: N m).
    pub fn add_torque(self, torque: Vec3) {
        todo!()
    }

    /// Adds an impulse at the center of mass (unit: kg m/s).
    pub fn add_impulse(self, impulse: Vec3) {
        todo!()
    }

    /// Adds an impulse at a point in world space. C++ calls it `AddImpulse`.
    pub fn add_impulse_at(self, impulse: Vec3, position: RVec3) {
        todo!()
    }

    /// Adds an angular impulse (unit: N m s).
    pub fn add_angular_impulse(self, angular_impulse: Vec3) {
        todo!()
    }

    /// Removes the force of the next step.
    pub fn reset_force(self) {
        todo!()
    }

    /// Removes the torque of the next step.
    pub fn reset_torque(self) {
        todo!()
    }

    /// Removes velocity, force and torque.
    pub fn reset_motion(self) {
        todo!()
    }

    /// Sets the velocity that moves the body to the target in `delta_time`.
    pub fn move_kinematic(self, target_position: RVec3, target_rotation: Quat, delta_time: f32) {
        todo!()
    }

    /// Lets the body float. Returns false when it is not in the fluid. A buoyancy of 1 floats in the fluid, and more floats
    /// higher.
    pub fn apply_buoyancy_impulse(
        self,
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

    /// As [`apply_buoyancy_impulse`](Self::apply_buoyancy_impulse), with a known volume. The center of buoyancy is relative
    /// to the center of mass, in world space.
    pub fn apply_buoyancy_impulse_volume(
        self,
        volume: &SubmergedVolume,
        buoyancy: f32,
        linear_drag: f32,
        angular_drag: f32,
        fluid_velocity: Vec3,
        gravity: Vec3,
        delta_time: f32,
    ) -> bool {
        todo!()
    }

    /// See [`BodyRef::get_user_data`].
    pub fn set_user_data(self, user_data: u64) {
        todo!()
    }

    /// See [`BodyRef::get_max_linear_velocity`].
    pub fn set_max_linear_velocity(self, velocity: f32) {
        todo!()
    }

    /// See [`BodyRef::get_max_angular_velocity`].
    pub fn set_max_angular_velocity(self, velocity: f32) {
        todo!()
    }

    /// Lowers the linear velocity to the maximum.
    pub fn clamp_linear_velocity(self) {
        todo!()
    }

    /// Lowers the angular velocity to the maximum.
    pub fn clamp_angular_velocity(self) {
        todo!()
    }

    /// See [`BodyRef::get_linear_damping`].
    pub fn set_linear_damping(self, damping: f32) {
        todo!()
    }

    /// See [`BodyRef::get_angular_damping`].
    pub fn set_angular_damping(self, damping: f32) {
        todo!()
    }

    /// See [`BodyRef::get_gravity_factor`].
    pub fn set_gravity_factor(self, factor: f32) {
        todo!()
    }

    /// Marks the contacts of the last step as not valid. Returns true the first time.
    pub fn invalidate_contact_cache_internal(self) -> bool {
        todo!()
    }

    /// The opposite of [`invalidate_contact_cache_internal`](Self::invalidate_contact_cache_internal).
    pub fn validate_contact_cache_internal(self) {
        todo!()
    }

    /// For the simulation: moves the body along the axes that are not locked.
    pub fn add_position_step(self, linear_velocity_times_delta_time: Vec3) {
        todo!()
    }

    /// For the simulation: the opposite of [`add_position_step`](Self::add_position_step).
    pub fn sub_position_step(self, linear_velocity_times_delta_time: Vec3) {
        todo!()
    }

    /// For the simulation: rotates the body.
    pub fn add_rotation_step(self, angular_velocity_times_delta_time: Vec3) {
        todo!()
    }

    /// For the simulation: the opposite of [`add_rotation_step`](Self::add_rotation_step).
    pub fn sub_rotation_step(self, angular_velocity_times_delta_time: Vec3) {
        todo!()
    }

    /// For the simulation: sets the linear velocity along the axes that are not locked.
    pub fn apply_linear_velocity_step(self, velocity: Vec3) {
        todo!()
    }

    /// For the simulation: adds to the linear velocity.
    pub fn add_linear_velocity_step(self, change: Vec3) {
        todo!()
    }

    /// For the simulation: subtracts from the linear velocity.
    pub fn sub_linear_velocity_step(self, change: Vec3) {
        todo!()
    }

    /// For the simulation: sets the angular velocity.
    pub fn apply_angular_velocity_step(self, velocity: Vec3) {
        todo!()
    }

    /// For the simulation: adds to the angular velocity.
    pub fn add_angular_velocity_step(self, change: Vec3) {
        todo!()
    }

    /// For the simulation: subtracts from the angular velocity.
    pub fn sub_angular_velocity_step(self, change: Vec3) {
        todo!()
    }

    /// For the simulation: the gyroscopic force of one step.
    pub fn apply_gyroscopic_force_internal(self, body_rotation: Quat, delta_time: f32) {
        todo!()
    }

    /// For the simulation: force, torque, gravity and damping of one step.
    pub fn apply_force_torque_and_drag_internal(self, body_rotation: Quat, gravity: Vec3, delta_time: f32) {
        todo!()
    }

    /// See [`BodyRef::get_island_index_internal`].
    pub fn set_island_index_internal(self, index: u32) {
        todo!()
    }

    /// For the simulation: updates the bounding box after a change of the position.
    pub fn calculate_world_space_bounds_internal(self) {
        todo!()
    }

    /// For the simulation: starts to measure the movement at these points again, which are relative to the sleep offset.
    pub fn reset_sleep_test_spheres(self, points: &[RVec3; 3]) {
        todo!()
    }

    /// For the simulation: adds to the sleep timer and compares it.
    pub fn accumulate_sleep_time(self, delta_time: f32, time_before_sleep: f32) -> ECanSleep {
        todo!()
    }

    /// For the simulation: measures if the body moves less than `max_movement`.
    pub fn update_sleep_state_internal(self, delta_time: f32, max_movement: f32, time_before_sleep: f32) -> ECanSleep {
        todo!()
    }
}

impl<'a> BodyMut<'a> {
    pub(crate) fn new(index: u32, arrays: &'a BodyArrays, cold: &'a mut ColdBody) -> Self {
        Self { index, arrays, cold }
    }

    /// For the functions that read.
    pub fn as_ref(&self) -> BodyRef<'_> {
        BodyRef { index: self.index, arrays: self.arrays, cold: self.cold }
    }

    /// For the functions that change velocities, forces and flags.
    pub fn as_step(&self) -> BodyStep<'_> {
        BodyStep(self.as_ref())
    }

    /// See [`BodyRef::get_motion_type`]. The body must have [`BodyRef::can_be_kinematic_or_dynamic`], and an active body
    /// cannot become static.
    pub fn set_motion_type(&mut self, motion_type: EMotionType) {
        todo!()
    }

    /// See [`BodyRef::get_collision_group`].
    pub fn set_collision_group(&mut self, group: CollisionGroup) {
        todo!()
    }

    /// Changes everything. The body must not be in the broad phase. After an error the body did not change.
    pub fn apply_body_creation_settings(
        &mut self,
        settings: &BodyCreationSettings,
        layer_interface: &dyn BroadPhaseLayerInterface,
    ) -> std::result::Result<(), CreateBodyError> {
        todo!()
    }

    /// Sets the mass and the axes in which the body can move.
    pub fn set_mass_properties(
        &mut self,
        allowed_dofs: EAllowedDOFs,
        mass_properties: &MassProperties,
    ) -> std::result::Result<(), CreateBodyError> {
        todo!()
    }

    /// See [`BodyRef::get_inverse_mass`]. The inertia does not change.
    pub fn set_inverse_mass(&mut self, inverse_mass: f32) {
        todo!()
    }

    /// See [`BodyRef::get_inverse_inertia_diagonal`].
    pub fn set_inverse_inertia(&mut self, diagonal: Vec3, rotation: Quat) {
        todo!()
    }

    /// Changes the mass, and the inertia with the same factor.
    pub fn scale_to_mass(&mut self, mass: f32) {
        todo!()
    }

    /// See [`BodyRef::get_num_velocity_steps_override`]. At most 255.
    pub fn set_num_velocity_steps_override(&mut self, n: u32) {
        todo!()
    }

    /// See [`BodyRef::get_num_position_steps_override`]. At most 255.
    pub fn set_num_position_steps_override(&mut self, n: u32) {
        todo!()
    }

    /// Moves the body and updates its bounding box, but not the broad phase. Use
    /// [`BodyInterface::set_position_and_rotation`](crate::BodyInterface::set_position_and_rotation).
    pub fn set_position_and_rotation_internal(&mut self, position: RVec3, rotation: Quat, reset_sleep_timer: bool) {
        todo!()
    }

    /// Keeps the position after a change of the shape. Use
    /// [`BodyInterface::notify_shape_changed`](crate::BodyInterface::notify_shape_changed).
    pub fn update_center_of_mass_internal(&mut self, previous_center_of_mass: Vec3, update_mass_properties: bool) {
        todo!()
    }

    /// Changes the shape, but not the broad phase. Use [`BodyInterface::set_shape`](crate::BodyInterface::set_shape).
    pub fn set_shape_internal(&mut self, shape: Shape, update_mass_properties: bool) {
        todo!()
    }

    /// Changes the layer, but not the broad phase. Use
    /// [`BodyInterface::set_object_layer`](crate::BodyInterface::set_object_layer).
    pub fn set_object_layer_internal(&mut self, layer: ObjectLayer, layer_interface: &dyn BroadPhaseLayerInterface) {
        todo!()
    }

    /// Restores what [`BodyRef::save_state`] saved.
    pub fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }
}
