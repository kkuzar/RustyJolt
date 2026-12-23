// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The collectors of the contacts: `ContactCollector` and `ContactCastCollector` of C++.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::*;
use rustyjolt_math::{RVec3, Vec3};
use std::sync::Arc;

/// Makes a contact from a hit with a body. C++: `sFillContactProperties`.
fn fill_contact_properties(
    character: &CharacterVirtual,
    body: BodyRef,
    base_offset: RVec3,
    context: &TransformedShape,
    result: &CollideShapeResult,
) -> CharacterContact {
    let (linear_velocity, angular_velocity) = character.get_adjusted_body_velocity(body);
    let up = character.base.up;
    let position = base_offset + result.contact_point_on2;
    let contact_normal = -result.penetration_axis.normalized_or(Vec3::zero());
    let mut surface_normal = context.get_world_space_surface_normal(result.sub_shape_id2, position);
    // 1 degree of slop: a perpendicular face is not a back face
    let is_back_facing_contact = contact_normal.dot(surface_normal) < -0.0174524;
    if is_back_facing_contact {
        surface_normal = -surface_normal;
    }
    if contact_normal.dot(up) > surface_normal.dot(up) {
        surface_normal = contact_normal;
    }
    CharacterContact {
        key: ContactKey::body(result.body_id2, result.sub_shape_id2),
        position,
        linear_velocity: linear_velocity
            + angular_velocity.cross(Vec3::from(position - body.get_center_of_mass_position())),
        contact_normal,
        surface_normal,
        distance: -result.penetration_depth,
        motion_type_b: body.get_motion_type(),
        is_sensor_b: body.is_sensor(),
        user_data: body.get_user_data(),
        material: context.get_material(result.sub_shape_id2),
        is_back_facing_contact,
        ..Default::default()
    }
}

/// Makes a contact from a hit with a character. C++: `sFillCharacterContactProperties`.
fn fill_character_contact_properties(
    other: &Arc<CharacterHandle>,
    base_offset: RVec3,
    result: &CollideShapeResult,
) -> CharacterContact {
    let state = other.get_state();
    let contact_normal = -result.penetration_axis.normalized_or(Vec3::zero());
    CharacterContact {
        key: ContactKey::character(other.get_id(), result.sub_shape_id2),
        position: base_offset + result.contact_point_on2,
        linear_velocity: state.linear_velocity,
        contact_normal,
        surface_normal: contact_normal,
        distance: -result.penetration_depth,
        motion_type_b: EMotionType::Kinematic, // It cannot be moved directly
        character_b: Some(other.clone()),
        user_data: state.user_data,
        ..Default::default()
    }
}

/// What both collectors know while the query runs.
pub(super) struct HitContext<'a> {
    system: &'a PhysicsSystem,
    character: &'a CharacterVirtual,
    base_offset: RVec3,
    /// The character of the next hits.
    other: Option<Arc<CharacterHandle>>,
    /// The shape of the next hits, with its own clone of the shape for the normal and the material.
    shape: Option<TransformedShape>,
    early_out_fraction: f32,
}

impl<'a> HitContext<'a> {
    pub(super) fn new(
        system: &'a PhysicsSystem,
        character: &'a CharacterVirtual,
        base_offset: RVec3,
        early_out_fraction: f32,
    ) -> Self {
        Self { system, character, base_offset, other: None, shape: None, early_out_fraction }
    }

    /// The contact of a hit, `None` when the body is gone or the filter rejects it.
    fn contact(&self, result: &CollideShapeResult, accept: impl Fn(BodyRef) -> bool) -> Option<CharacterContact> {
        if result.body_id2.is_invalid() {
            // A hit with another character. C++ uses a null pointer without it
            debug_assert!(self.other.is_some());
            return Some(fill_character_contact_properties(self.other.as_ref()?, self.base_offset, result));
        }
        let lock = self.system.get_body_lock_interface().read(result.body_id2)?;
        let body = lock.body();
        if !body.is_in_broad_phase() || !accept(body) {
            return None;
        }
        // C++ uses a null pointer for a hit of a body without a context
        let shape = self.shape.as_ref()?;
        Some(fill_contact_properties(self.character, body, self.base_offset, shape, result))
    }
}

/// The functions of the collectors that only access the `HitContext`.
macro_rules! hit_context {
    () => {
        fn get_early_out_fraction(&self) -> f32 {
            self.hits.early_out_fraction
        }

        fn reset_early_out_fraction(&mut self, fraction: f32) {
            self.hits.early_out_fraction = fraction;
        }

        fn set_context(&mut self, context: Option<&TransformedShape>) {
            self.hits.shape = context.cloned();
        }

        fn get_context(&self) -> Option<&TransformedShape> {
            self.hits.shape.as_ref()
        }
    };
}

/// Collects all contacts of `CollideShape`.
pub(super) struct ContactCollector<'a> {
    pub(super) hits: HitContext<'a>,
    pub(super) contacts: &'a mut Vec<CharacterContact>,
    pub(super) max_hits_exceeded: bool,
}

impl ContactCollector<'_> {
    /// Removes contacts of one body with almost the same normal, the more distant ones.
    fn reduce_hits(&mut self) {
        let cos_max_angle = self.hits.character.hit_reduction_cos_max_angle;
        let contacts = &mut *self.contacts;
        for i in (0..contacts.len()).rev() {
            for j in (0..i).rev() {
                let (a, b) = (&contacts[i], &contacts[j]);
                if a.key.is_same_body(&b.key) && a.contact_normal.dot(b.contact_normal) > cos_max_angle {
                    let i_is_last = i == contacts.len() - 1;
                    if a.distance > b.distance {
                        contacts.swap_remove(i);
                        break;
                    }
                    contacts.swap_remove(j);
                    // `i` is now at `j`, the outer loop comes to it later
                    if i_is_last {
                        break;
                    }
                }
            }
        }
    }
}

impl CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> for ContactCollector<'_> {
    hit_context!();

    fn add_hit(&mut self, result: &CollideShapeResult) {
        let max_hits = self.hits.character.max_num_hits as usize;
        if self.contacts.len() == max_hits {
            self.max_hits_exceeded = true;
            if self.hits.character.hit_reduction_cos_max_angle > -1.0 {
                self.reduce_hits();
            }
            if self.contacts.len() == max_hits {
                self.force_early_out();
                return;
            }
        }
        let contact = self.hits.contact(result, |_| true);
        self.contacts.extend(contact);
    }
}

impl CharacterCollideShapeCollector for ContactCollector<'_> {
    fn set_other_character(&mut self, other: Option<&Arc<CharacterHandle>>) {
        self.hits.other = other.cloned();
    }
}

/// Keeps the first contact of `CastShape` that moves the character into something. With `IGNORE_INITIAL_OVERLAP` the
/// contacts at the start do not count.
pub(super) struct ContactCastCollector<'a, const IGNORE_INITIAL_OVERLAP: bool> {
    pub(super) hits: HitContext<'a>,
    pub(super) displacement: Vec3,
    pub(super) ignored_contacts: &'a [ContactKey],
    pub(super) contact: CharacterContact,
}

impl<const IGNORE_INITIAL_OVERLAP: bool> CollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>
    for ContactCastCollector<'_, IGNORE_INITIAL_OVERLAP>
{
    hit_context!();

    fn add_hit(&mut self, result: &ShapeCastResult) {
        // The characters can give a hit after a better one of the world
        if result.fraction < self.contact.fraction
            && (!IGNORE_INITIAL_OVERLAP || result.fraction > 0.0)
            && result.base.penetration_axis.dot(self.displacement) > 0.0
        {
            let (body, sub_shape) = (result.base.body_id2, result.base.sub_shape_id2);
            // The character ID is not compared, as in C++
            if self.ignored_contacts.iter().any(|c| c.body_b == body && c.sub_shape_id_b == sub_shape) {
                return;
            }
            // A sweep sends no "added" callbacks, so sensors can be skipped
            let Some(mut contact) = self.hits.contact(&result.base, |body| !body.is_sensor()) else { return };
            contact.fraction = result.fraction;
            let character = self.hits.character;
            if contact.distance + contact.contact_normal.dot(self.displacement) < -character.collision_tolerance
                && character.validate_contact(&contact)
            {
                self.update_early_out_fraction(contact.fraction);
                self.contact = contact;
            }
        }
    }
}

impl<const IGNORE_INITIAL_OVERLAP: bool> CharacterCastShapeCollector
    for ContactCastCollector<'_, IGNORE_INITIAL_OVERLAP>
{
    fn set_other_character(&mut self, other: Option<&Arc<CharacterHandle>>) {
        self.hits.other = other.cloned();
    }
}
