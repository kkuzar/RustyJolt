// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_core::{HASH_SEED, Hash, hash_bytes};
use rustyjolt_math::{RVec3, Vec3};
use rustyjolt_stream::{BinaryState, StreamIn, binary_state};
use std::io::Result;
use std::sync::Arc;

/// Names a contact of a character: the body or the character, and the part of it. C++ calls it `CharacterContactKey`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ContactKey {
    /// The body that is touched, or [`BodyID::INVALID`].
    pub body_b: BodyID,
    /// The character that is touched, or [`CharacterID::INVALID`].
    pub character_id_b: CharacterID,
    /// The part of the body or character.
    pub sub_shape_id_b: SubShapeID,
}

binary_state!(ContactKey { body_b, character_id_b, sub_shape_id_b });

impl ContactKey {
    /// A contact with a body.
    pub fn body(body_b: BodyID, sub_shape_id_b: SubShapeID) -> Self {
        Self { body_b, sub_shape_id_b, ..Self::default() }
    }

    /// A contact with a character.
    pub fn character(character_id_b: CharacterID, sub_shape_id_b: SubShapeID) -> Self {
        Self { character_id_b, sub_shape_id_b, ..Self::default() }
    }

    /// If both are contacts with the same body or character.
    pub fn is_same_body(&self, other: &Self) -> bool {
        self.body_b == other.body_b && self.character_id_b == other.character_id_b
    }
}

impl Hash for ContactKey {
    fn get_hash(&self) -> u64 {
        [self.body_b.get_index_and_sequence_number(), self.character_id_b.get_value(), self.sub_shape_id_b.get_value()]
            .iter()
            .fold(HASH_SEED, |hash, value| hash_bytes(&value.to_le_bytes(), hash))
    }
}

/// A contact of a character.
#[derive(Clone)]
pub struct CharacterContact {
    /// The base class of C++.
    pub key: ContactKey,
    /// Where the character makes contact.
    pub position: RVec3,
    /// The velocity of the contact point.
    pub linear_velocity: Vec3,
    /// The contact normal, towards the character.
    pub contact_normal: Vec3,
    /// The normal of the surface, flipped for a back face, and the contact normal when that points up more.
    pub surface_normal: Vec3,
    /// The distance to the contact: not more than 0 is a real contact, more is a predicted one.
    pub distance: f32,
    /// Where on a cast the contact is.
    pub fraction: f32,
    /// The motion type of B.
    pub motion_type_b: EMotionType,
    /// If B is a sensor.
    pub is_sensor_b: bool,
    /// The character that is touched. It is not saved.
    pub character_b: Option<Arc<CharacterHandle>>,
    /// The user data of B. It is not saved.
    pub user_data: u64,
    /// The material of B. It is not saved.
    pub material: PhysicsMaterialRef,
    /// If the character really collided with it.
    pub had_collision: bool,
    /// If the listener rejected it, or B is a sensor.
    pub was_discarded: bool,
    /// If the velocity of the contact point can push the character.
    pub can_push_character: bool,
    /// If the contact is with a back face. It is not saved.
    pub is_back_facing_contact: bool,
}

/// C++ leaves most fields of a new contact without a value.
impl Default for CharacterContact {
    fn default() -> Self {
        Self {
            key: ContactKey::default(),
            position: RVec3::zero(),
            linear_velocity: Vec3::zero(),
            contact_normal: Vec3::zero(),
            surface_normal: Vec3::zero(),
            distance: 0.0,
            fraction: 0.0,
            motion_type_b: EMotionType::Static,
            is_sensor_b: false,
            character_b: None,
            user_data: 0,
            material: default_physics_material().clone(),
            had_collision: false,
            was_discarded: false,
            can_push_character: true,
            is_back_facing_contact: false,
        }
    }
}

impl CharacterContact {
    /// Saves the contact, without its character, user data and material.
    pub fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.key.save_binary_state(stream)?;
        self.position.save_binary_state(stream)?;
        self.linear_velocity.save_binary_state(stream)?;
        self.contact_normal.save_binary_state(stream)?;
        self.surface_normal.save_binary_state(stream)?;
        self.distance.save_binary_state(stream)?;
        self.fraction.save_binary_state(stream)?;
        self.motion_type_b.save_binary_state(stream)?;
        self.is_sensor_b.save_binary_state(stream)?;
        self.had_collision.save_binary_state(stream)?;
        self.was_discarded.save_binary_state(stream)?;
        self.can_push_character.save_binary_state(stream)
    }

    /// Restores what [`save_state`](Self::save_state) saved. What is not saved gets its default.
    pub fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        let stream = &mut StreamIn::without_factory(stream);
        self.key.restore_binary_state(stream)?;
        self.position.restore_binary_state(stream)?;
        self.linear_velocity.restore_binary_state(stream)?;
        self.contact_normal.restore_binary_state(stream)?;
        self.surface_normal.restore_binary_state(stream)?;
        self.distance.restore_binary_state(stream)?;
        self.fraction.restore_binary_state(stream)?;
        self.motion_type_b.restore_binary_state(stream)?;
        self.is_sensor_b.restore_binary_state(stream)?;
        self.had_collision.restore_binary_state(stream)?;
        self.was_discarded.restore_binary_state(stream)?;
        self.can_push_character.restore_binary_state(stream)?;
        self.character_b = None;
        self.user_data = 0;
        self.material = default_physics_material().clone();
        Ok(())
    }
}

/// What a listener can change about a contact.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CharacterContactSettings {
    /// If the other object can push the character with its velocity.
    pub can_push_character: bool,
    /// If the character can push the other object.
    pub can_receive_impulses: bool,
}

impl Default for CharacterContactSettings {
    fn default() -> Self {
        Self { can_push_character: true, can_receive_impulses: true }
    }
}

/// The callbacks of a [`CharacterVirtual`]. A callback cannot change its own character; change the settings or the
/// velocities that it gets. Several characters can share a listener, also in different threads.
pub trait CharacterContactListener: Send + Sync {
    /// Can change the velocity of a body as the character sees it. As in C++ it runs while the body is locked for
    /// reading, so body access is not possible here: use only `body2`, not the body interface or a body lock. Another
    /// body can share the lock.
    fn on_adjust_body_velocity(
        &self,
        _character: &CharacterVirtual,
        _body2: BodyRef,
        _linear_velocity: &mut Vec3,
        _angular_velocity: &mut Vec3,
    ) {
    }

    /// Can reject a contact with a body.
    fn on_contact_validate(&self, _character: &CharacterVirtual, _contact: &CharacterContact) -> bool {
        true
    }

    /// A new contact with a body.
    fn on_contact_added(
        &self,
        _character: &CharacterVirtual,
        _contact: &CharacterContact,
        _settings: &mut CharacterContactSettings,
    ) {
    }

    /// A contact with a body that was there before.
    fn on_contact_persisted(
        &self,
        _character: &CharacterVirtual,
        _contact: &CharacterContact,
        _settings: &mut CharacterContactSettings,
    ) {
    }

    /// A contact with a body ended.
    fn on_contact_removed(&self, _character: &CharacterVirtual, _body_id2: BodyID, _sub_shape_id2: SubShapeID) {}

    /// Can reject a contact with a character.
    fn on_character_contact_validate(&self, _character: &CharacterVirtual, _contact: &CharacterContact) -> bool {
        true
    }

    /// A new contact with a character.
    fn on_character_contact_added(
        &self,
        _character: &CharacterVirtual,
        _contact: &CharacterContact,
        _settings: &mut CharacterContactSettings,
    ) {
    }

    /// A contact with a character that was there before.
    fn on_character_contact_persisted(
        &self,
        _character: &CharacterVirtual,
        _contact: &CharacterContact,
        _settings: &mut CharacterContactSettings,
    ) {
    }

    /// A contact with a character ended.
    fn on_character_contact_removed(
        &self,
        _character: &CharacterVirtual,
        _other_character_id: CharacterID,
        _sub_shape_id2: SubShapeID,
    ) {
    }

    /// Can change the velocity with which the character slides along a contact with a body.
    fn on_contact_solve(
        &self,
        _character: &CharacterVirtual,
        _body_id2: BodyID,
        _sub_shape_id2: SubShapeID,
        _contact_position: RVec3,
        _contact_normal: Vec3,
        _contact_velocity: Vec3,
        _contact_material: &PhysicsMaterialRef,
        _character_velocity: Vec3,
        _new_character_velocity: &mut Vec3,
    ) {
    }

    /// As [`on_contact_solve`](Self::on_contact_solve), for a contact with a character.
    fn on_character_contact_solve(
        &self,
        _character: &CharacterVirtual,
        _other_character: &Arc<CharacterHandle>,
        _sub_shape_id2: SubShapeID,
        _contact_position: RVec3,
        _contact_normal: Vec3,
        _contact_velocity: Vec3,
        _contact_material: &PhysicsMaterialRef,
        _character_velocity: Vec3,
        _new_character_velocity: &mut Vec3,
    ) {
    }
}

/// What the queries of a character collide with. C++ passes the four filters to each function.
#[derive(Clone, Copy)]
#[allow(missing_docs)]
pub struct CharacterFilters<'a> {
    pub broad_phase_layer: &'a dyn BroadPhaseLayerFilter,
    pub object_layer: &'a dyn ObjectLayerFilter,
    pub body: &'a dyn BodyFilter,
    pub shape: ShapeFilterArg<'a>,
}

/// Collides with everything.
impl Default for CharacterFilters<'_> {
    fn default() -> Self {
        Self { broad_phase_layer: &(), object_layer: &(), body: &(), shape: ShapeFilterArg::default() }
    }
}
