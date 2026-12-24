// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `CharacterVirtual.h`: a character that is not a body and moves by collision queries.

mod check_collision;
mod collectors;
mod contact;
#[cfg(feature = "debug-renderer")]
mod draw;
mod ground;
mod move_shape;
mod shape_and_body;
mod solve;
mod stairs;
mod state;
mod sweep;
mod tracking;
mod update;

pub use contact::*;
pub use move_shape::*;
pub use solve::*;
pub use stairs::*;

use super::character_base::character_base_getters;
use super::character_vs_character::character_center_of_mass_transform;
use crate::*;
use rustyjolt_core::UnorderedMap;
use rustyjolt_math::{Quat, RMat44, RVec3, Vec3, acos};
use std::sync::Arc;

/// The settings of a [`CharacterVirtual`].
#[derive(Clone)]
pub struct CharacterVirtualSettings {
    /// The base class of C++.
    pub base: CharacterBaseSettings,
    /// The ID, which decides the order of contacts. Set it when a simulation must repeat.
    pub id: CharacterID,
    /// The mass, to push bodies down (unit: kg).
    pub mass: f32,
    /// The largest force with which the character pushes bodies (unit: N).
    pub max_strength: f32,
    /// Moves the shape in the space of the character.
    pub shape_offset: Vec3,
    /// How to treat the back of triangles.
    pub back_face_mode: EBackFaceMode,
    /// How far outside of the shape contacts are predicted.
    pub predictive_contact_distance: f32,
    /// The maximum number of collision loops.
    pub max_collision_iterations: u32,
    /// The maximum number of steps of the solver.
    pub max_constraint_iterations: u32,
    /// The update ends when less than this time remains.
    pub min_time_remaining: f32,
    /// How deep the character can be in the geometry.
    pub collision_tolerance: f32,
    /// How far the character stays away from the geometry.
    pub character_padding: f32,
    /// The maximum number of contacts.
    pub max_num_hits: u32,
    /// Contacts with normals that differ less than this can be merged when there are too many; -1 turns it off.
    pub hit_reduction_cos_max_angle: f32,
    /// How fast a penetration is resolved: 1 is all in one update.
    pub penetration_recovery_speed: f32,
    /// The shape of a kinematic body that moves with the character, so that others can find it.
    pub inner_body_shape: Option<Shape>,
    /// The ID of that body, or [`BodyID::INVALID`] for the next free one.
    pub inner_body_id_override: BodyID,
    /// The layer of that body.
    pub inner_body_layer: ObjectLayer,
}

/// Takes the next [`CharacterID`].
impl Default for CharacterVirtualSettings {
    fn default() -> Self {
        Self {
            base: CharacterBaseSettings::default(),
            id: CharacterID::next_character_id(),
            mass: 70.0,
            max_strength: 100.0,
            shape_offset: Vec3::zero(),
            back_face_mode: EBackFaceMode::CollideWithBackFaces,
            predictive_contact_distance: 0.1,
            max_collision_iterations: 5,
            max_constraint_iterations: 15,
            min_time_remaining: 1.0e-4,
            collision_tolerance: 1.0e-3,
            character_padding: 0.02,
            max_num_hits: 256,
            hit_reduction_cos_max_angle: 0.999,
            penetration_recovery_speed: 1.0,
            inner_body_shape: None,
            inner_body_id_override: BodyID::INVALID,
            inner_body_layer: ObjectLayer::default(),
        }
    }
}

/// What the listener knows about a contact.
#[derive(Clone, Copy, Default)]
struct ListenerContactValue {
    settings: CharacterContactSettings,
    count: i32,
}

/// A character without a body in the world. The user owns it and moves it with [`update`](Self::update). Call
/// [`destroy`](Self::destroy) to remove its inner body.
pub struct CharacterVirtual {
    base: CharacterBase,
    shared: Arc<CharacterHandle>,
    id: CharacterID,
    listener: Option<Arc<dyn CharacterContactListener>>,
    character_vs_character: Option<Arc<dyn CharacterVsCharacterCollision>>,
    back_face_mode: EBackFaceMode,
    predictive_contact_distance: f32,
    max_collision_iterations: u32,
    max_constraint_iterations: u32,
    min_time_remaining: f32,
    collision_tolerance: f32,
    character_padding: f32,
    max_num_hits: u32,
    hit_reduction_cos_max_angle: f32,
    penetration_recovery_speed: f32,
    enhanced_internal_edge_removal: bool,
    mass: f32,
    max_strength: f32,
    shape_offset: Vec3,
    /// Of the base, not of the center of mass.
    position: RVec3,
    rotation: Quat,
    linear_velocity: Vec3,
    active_contacts: Vec<CharacterContact>,
    tracking_contact_changes: i32,
    listener_contacts: UnorderedMap<ContactKey, ListenerContactValue>,
    last_delta_time: f32,
    max_hits_exceeded: bool,
    user_data: u64,
    inner_body_id: BodyID,
    #[cfg(feature = "debug-renderer")]
    drawing: draw::CharacterDrawing,
}

impl CharacterVirtual {
    /// A character, with its inner body in the world when the settings have a shape for it. `Err` when there is no
    /// shape, or the inner body cannot be made; C++ goes on without it.
    pub fn new(
        settings: &CharacterVirtualSettings,
        position: RVec3,
        rotation: Quat,
        user_data: u64,
        system: &PhysicsSystem,
    ) -> Result<Self, CreateBodyError> {
        debug_assert!(!settings.id.is_invalid());
        let base = CharacterBase::new(&settings.base)?;
        let state = CharacterState {
            position,
            rotation,
            shape: base.shape.clone(),
            shape_offset: settings.shape_offset,
            up: base.up,
            character_padding: settings.character_padding,
            linear_velocity: Vec3::zero(),
            user_data,
            is_alive: true,
        };
        let mut character = Self {
            base,
            shared: Arc::new(CharacterHandle::new(settings.id, state)),
            id: settings.id,
            listener: None,
            character_vs_character: None,
            back_face_mode: settings.back_face_mode,
            predictive_contact_distance: settings.predictive_contact_distance,
            max_collision_iterations: settings.max_collision_iterations,
            max_constraint_iterations: settings.max_constraint_iterations,
            min_time_remaining: settings.min_time_remaining,
            collision_tolerance: settings.collision_tolerance,
            character_padding: settings.character_padding,
            max_num_hits: settings.max_num_hits,
            hit_reduction_cos_max_angle: settings.hit_reduction_cos_max_angle,
            penetration_recovery_speed: settings.penetration_recovery_speed,
            enhanced_internal_edge_removal: settings.base.enhanced_internal_edge_removal,
            mass: settings.mass,
            max_strength: settings.max_strength,
            shape_offset: settings.shape_offset,
            position,
            rotation,
            linear_velocity: Vec3::zero(),
            active_contacts: Vec::new(),
            tracking_contact_changes: 0,
            listener_contacts: UnorderedMap::default(),
            last_delta_time: 1.0 / 60.0,
            max_hits_exceeded: false,
            user_data,
            inner_body_id: BodyID::INVALID,
            #[cfg(feature = "debug-renderer")]
            drawing: Default::default(),
        };

        if let Some(shape) = &settings.inner_body_shape {
            let mut body = BodyCreationSettings::new(
                shape.clone(),
                character.get_inner_body_position(),
                rotation,
                EMotionType::Kinematic,
                settings.inner_body_layer,
            );
            body.allow_sleeping = false; // So that it gets sensor callbacks
            body.user_data = user_data;
            let bodies = system.get_body_interface();
            let id = if settings.inner_body_id_override.is_invalid() {
                bodies.create_body(&body)?
            } else {
                bodies.create_body_with_id(settings.inner_body_id_override, &body)?;
                settings.inner_body_id_override
            };
            if bodies.add_body(id, EActivation::Activate).is_err() {
                bodies.destroy_body(id);
                return Err(CreateBodyError::OutOfNodes);
            }
            character.inner_body_id = id;
        }
        Ok(character)
    }

    /// Removes the inner body. C++ does this in the destructor. A character that is only dropped leaves its body in the
    /// world.
    pub fn destroy(self, system: &PhysicsSystem) {
        if !self.inner_body_id.is_invalid() {
            let bodies = system.get_body_interface();
            bodies.remove_body(self.inner_body_id);
            bodies.destroy_body(self.inner_body_id);
        }
    }

    /// Writes what others can read. Call it after each change of one of these fields.
    fn publish(&self) {
        self.shared.set_state(CharacterState {
            position: self.position,
            rotation: self.rotation,
            shape: self.base.shape.clone(),
            shape_offset: self.shape_offset,
            up: self.base.up,
            character_padding: self.character_padding,
            linear_velocity: self.linear_velocity,
            user_data: self.user_data,
            is_alive: true,
        });
    }

    character_base_getters!();

    /// Sets the steepest slope that the character can walk on (radians).
    pub fn set_max_slope_angle(&mut self, max_slope_angle: f32) {
        self.base.set_max_slope_angle(max_slope_angle);
    }

    /// Sets the up direction.
    pub fn set_up(&mut self, up: Vec3) {
        self.base.set_up(up);
        self.publish();
    }

    /// Only a contact behind this plane can support the character.
    pub fn set_supporting_volume(&mut self, plane: rustyjolt_geometry::Plane) {
        self.base.set_supporting_volume(plane);
    }

    /// The ID.
    pub fn get_id(&self) -> CharacterID {
        self.id
    }

    /// What others see of this character, for [`CharacterVsCharacterCollisionSimple::add`].
    pub fn get_handle(&self) -> &Arc<CharacterHandle> {
        &self.shared
    }

    /// Sets the listener.
    pub fn set_listener(&mut self, listener: Option<Arc<dyn CharacterContactListener>>) {
        self.listener = listener;
    }

    /// The listener.
    pub fn get_listener(&self) -> Option<&Arc<dyn CharacterContactListener>> {
        self.listener.as_ref()
    }

    /// Sets how to collide with other characters.
    pub fn set_character_vs_character_collision(&mut self, collision: Option<Arc<dyn CharacterVsCharacterCollision>>) {
        self.character_vs_character = collision;
    }

    /// The linear velocity.
    pub fn get_linear_velocity(&self) -> Vec3 {
        self.linear_velocity
    }

    /// Sets the velocity for the next update.
    pub fn set_linear_velocity(&mut self, linear_velocity: Vec3) {
        self.linear_velocity = linear_velocity;
        self.publish();
    }

    /// The position of the base of the character.
    pub fn get_position(&self) -> RVec3 {
        self.position
    }

    /// The rotation of the base of the character.
    pub fn get_rotation(&self) -> Quat {
        self.rotation
    }

    /// The center of mass of the shape, with the padding.
    pub fn get_center_of_mass_position(&self) -> RVec3 {
        let offset = self.shape_offset + self.base.shape.get_center_of_mass();
        self.position + (self.rotation * offset + self.base.up * self.character_padding)
    }

    /// The transform of the base of the character.
    pub fn get_world_transform(&self) -> RMat44 {
        RMat44::rotation_translation(self.rotation, self.position)
    }

    /// The transform of the center of mass of the shape.
    pub fn get_center_of_mass_transform(&self) -> RMat44 {
        self.get_center_of_mass_transform_at(self.position, self.rotation, &self.base.shape)
    }

    /// The transform of the center of mass of a shape at a position. The center is that of the shape, not corrected for
    /// the padding.
    fn get_center_of_mass_transform_at(&self, position: RVec3, rotation: Quat, shape: &Shape) -> RMat44 {
        let padding_offset = self.base.up * self.character_padding;
        character_center_of_mass_transform(position, rotation, self.shape_offset, shape, padding_offset)
    }

    /// Where the inner body is.
    fn get_inner_body_position(&self) -> RVec3 {
        self.position + (self.rotation * self.shape_offset + self.base.up * self.character_padding)
    }

    /// The mass (unit: kg).
    pub fn get_mass(&self) -> f32 {
        self.mass
    }

    /// Sets the mass.
    pub fn set_mass(&mut self, mass: f32) {
        self.mass = mass;
    }

    /// The largest force with which the character pushes bodies (unit: N).
    pub fn get_max_strength(&self) -> f32 {
        self.max_strength
    }

    /// Sets the largest force.
    pub fn set_max_strength(&mut self, max_strength: f32) {
        self.max_strength = max_strength;
    }

    /// How fast a penetration is resolved.
    pub fn get_penetration_recovery_speed(&self) -> f32 {
        self.penetration_recovery_speed
    }

    /// Sets how fast a penetration is resolved.
    pub fn set_penetration_recovery_speed(&mut self, speed: f32) {
        self.penetration_recovery_speed = speed;
    }

    /// If ghost contacts with internal edges are removed.
    pub fn get_enhanced_internal_edge_removal(&self) -> bool {
        self.enhanced_internal_edge_removal
    }

    /// Sets if ghost contacts with internal edges are removed.
    pub fn set_enhanced_internal_edge_removal(&mut self, apply: bool) {
        self.enhanced_internal_edge_removal = apply;
    }

    /// How far the character stays away from the geometry.
    pub fn get_character_padding(&self) -> f32 {
        self.character_padding
    }

    /// The maximum number of contacts.
    pub fn get_max_num_hits(&self) -> u32 {
        self.max_num_hits
    }

    /// Sets the maximum number of contacts.
    pub fn set_max_num_hits(&mut self, max_num_hits: u32) {
        self.max_num_hits = max_num_hits;
    }

    /// See [`CharacterVirtualSettings::hit_reduction_cos_max_angle`].
    pub fn get_hit_reduction_cos_max_angle(&self) -> f32 {
        self.hit_reduction_cos_max_angle
    }

    /// Sets it.
    pub fn set_hit_reduction_cos_max_angle(&mut self, cos_max_angle: f32) {
        self.hit_reduction_cos_max_angle = cos_max_angle;
    }

    /// If there were more contacts than [`get_max_num_hits`](Self::get_max_num_hits) in the last query.
    pub fn get_max_hits_exceeded(&self) -> bool {
        self.max_hits_exceeded
    }

    /// The offset of the shape.
    pub fn get_shape_offset(&self) -> Vec3 {
        self.shape_offset
    }

    /// The user data.
    pub fn get_user_data(&self) -> u64 {
        self.user_data
    }

    /// The inner body, or [`BodyID::INVALID`].
    pub fn get_inner_body_id(&self) -> BodyID {
        self.inner_body_id
    }

    /// The shape in the world, with the inner body as its body.
    pub fn get_transformed_shape(&self) -> TransformedShape {
        let shape = self.base.shape.clone();
        TransformedShape::new(
            self.get_center_of_mass_position(),
            self.rotation,
            Some(shape),
            self.inner_body_id,
            SubShapeIDCreator::default(),
        )
    }

    /// The contacts of the last update.
    pub fn get_active_contacts(&self) -> &[CharacterContact] {
        &self.active_contacts
    }

    /// If there was a collision with this body in the last update.
    pub fn has_collided_with(&self, body: BodyID) -> bool {
        self.active_contacts.iter().any(|c| c.had_collision && c.key.body_b == body)
    }

    /// If there was a collision with this character in the last update.
    pub fn has_collided_with_character(&self, id: CharacterID) -> bool {
        self.active_contacts.iter().any(|c| c.had_collision && c.key.character_id_b == id)
    }

    /// The settings that make a character like this one.
    pub fn get_character_virtual_settings(&self, system: &PhysicsSystem) -> CharacterVirtualSettings {
        let mut settings = CharacterVirtualSettings {
            base: CharacterBaseSettings {
                up: self.base.up,
                supporting_volume: self.base.get_supporting_volume(),
                max_slope_angle: acos(self.base.get_cos_max_slope_angle()),
                enhanced_internal_edge_removal: self.enhanced_internal_edge_removal,
                shape: Some(self.base.shape.clone()),
            },
            id: self.id,
            mass: self.mass,
            max_strength: self.max_strength,
            shape_offset: self.shape_offset,
            back_face_mode: self.back_face_mode,
            predictive_contact_distance: self.predictive_contact_distance,
            max_collision_iterations: self.max_collision_iterations,
            max_constraint_iterations: self.max_constraint_iterations,
            min_time_remaining: self.min_time_remaining,
            collision_tolerance: self.collision_tolerance,
            character_padding: self.character_padding,
            max_num_hits: self.max_num_hits,
            hit_reduction_cos_max_angle: self.hit_reduction_cos_max_angle,
            penetration_recovery_speed: self.penetration_recovery_speed,
            inner_body_shape: None,
            inner_body_id_override: BodyID::INVALID,
            inner_body_layer: ObjectLayer::default(),
        };
        if let Some(lock) = system.get_body_lock_interface().read(self.inner_body_id) {
            let body = lock.body();
            settings.inner_body_shape = Some(body.get_shape().clone());
            settings.inner_body_id_override = body.get_id();
            settings.inner_body_layer = body.get_object_layer();
        }
        settings
    }
}

impl Drop for CharacterVirtual {
    fn drop(&mut self) {
        self.shared.set_dead();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn contact_state() {
        let contact = CharacterContact {
            key: ContactKey::character(CharacterID::new(7), SubShapeID::default()),
            distance: 0.5,
            motion_type_b: EMotionType::Kinematic,
            user_data: 3,
            had_collision: true,
            ..Default::default()
        };
        let mut state = StateRecorder::default();
        contact.save_state(&mut state).unwrap();
        let mut other = CharacterContact { user_data: 9, ..Default::default() };
        other.restore_state(&mut state).unwrap();
        assert_eq!((other.key, other.distance, other.had_collision), (contact.key, 0.5, true));
        assert_eq!((other.motion_type_b, other.user_data), (EMotionType::Kinematic, 0));
        assert!(!contact.key.is_same_body(&ContactKey::default()));
    }

    #[test]
    fn saved_delta_time() {
        let system = crate::PhysicsSystem::new(PhysicsSystemSettings {
            max_bodies: 1,
            num_body_mutexes: 0,
            max_body_pairs: 0,
            max_contact_constraints: 0,
            broad_phase_layer_interface: Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1)),
            object_vs_broad_phase_layer_filter: Arc::new(()),
            object_layer_pair_filter: Arc::new(()),
        })
        .unwrap();
        let mut settings = CharacterVirtualSettings::default();
        settings.base.shape = Some(SphereShape::new(0.5, None).unwrap().into());
        let new = || CharacterVirtual::new(&settings, RVec3::zero(), Quat::identity(), 0, &system).unwrap();
        let (mut saved, mut restored) = (new(), new());
        saved.update(&system, 0.25, Vec3::zero(), &CharacterFilters::default());
        let mut state = StateRecorder::default();
        saved.save_state(&mut state).unwrap();
        restored.restore_state(&mut state).unwrap();
        assert_eq!(restored.last_delta_time, 0.25);
    }

    #[test]
    fn getters_and_inner_body() {
        let system = PhysicsSystem::new(PhysicsSystemSettings {
            max_bodies: 2,
            num_body_mutexes: 0,
            max_body_pairs: 0,
            max_contact_constraints: 0,
            broad_phase_layer_interface: Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1)),
            object_vs_broad_phase_layer_filter: Arc::new(()),
            object_layer_pair_filter: Arc::new(()),
        })
        .unwrap();
        let shape: Shape = SphereShape::new(0.5, None).unwrap().into();
        let settings = CharacterVirtualSettings {
            base: CharacterBaseSettings { shape: Some(shape.clone()), ..Default::default() },
            shape_offset: Vec3::axis_y(),
            inner_body_shape: Some(shape),
            ..Default::default()
        };
        let position = RVec3::new(1.0, 2.0, 3.0);
        let mut character = CharacterVirtual::new(&settings, position, Quat::identity(), 9, &system).unwrap();
        let inner = character.get_inner_body_id();
        let bodies = system.get_body_interface();
        let padding = Vec3::new(0.0, 0.02, 0.0);
        let offset = Vec3::axis_y() + padding;
        assert_eq!((bodies.get_position(inner), bodies.get_user_data(inner)), (position + offset, 9));
        assert_eq!(character.get_center_of_mass_position(), position + offset);
        // The transform adds the padding last, as C++: with double precision this gives other bits
        assert_eq!(character.get_center_of_mass_transform().get_translation(), position + Vec3::axis_y() + padding);

        let handle = character.get_handle().clone();
        character.set_linear_velocity(Vec3::axis_x());
        character.set_position(&system, RVec3::zero());
        character.set_user_data(&system, 4);
        let state = handle.get_state();
        assert_eq!((state.position, state.linear_velocity, state.user_data), (RVec3::zero(), Vec3::axis_x(), 4));
        assert_eq!((bodies.get_position(inner), bodies.get_user_data(inner)), (RVec3::zero() + offset, 4));
        assert_eq!((handle.get_id(), state.is_alive), (settings.id, true));

        let copy = character.get_character_virtual_settings(&system);
        assert_eq!((copy.id, copy.inner_body_id_override), (settings.id, inner));
        assert!(copy.inner_body_shape.is_some() && copy.base.shape.is_some());
        assert!(!character.has_collided_with(inner) && character.get_active_contacts().is_empty());

        character.destroy(&system);
        assert!(!handle.get_state().is_alive);
        assert_eq!(system.get_num_bodies(), 0);
    }
}
