// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::collectors::{ContactCollector, HitContext};
use crate::*;
use rustyjolt_core::quick_sort;
use rustyjolt_math::{Quat, RVec3, Vec3};
use std::sync::Arc;

/// Passes the other character to a collector of the user as C++ does, in `set_user_data`, here with its ID.
struct UserData<'a, 'b>(&'a mut CollideShapeCollector<'b>);

impl CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> for UserData<'_, '_> {
    fn get_early_out_fraction(&self) -> f32 {
        self.0.get_early_out_fraction()
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.0.reset_early_out_fraction(fraction);
    }

    fn set_context(&mut self, context: Option<&TransformedShape>) {
        self.0.set_context(context);
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.0.get_context()
    }

    fn add_hit(&mut self, result: &CollideShapeResult) {
        self.0.add_hit(result);
    }

    fn reset(&mut self) {
        self.0.reset();
    }

    fn on_body(&mut self, body: BodyRef) {
        self.0.on_body(body);
    }

    fn on_body_end(&mut self) {
        self.0.on_body_end();
    }

    fn set_user_data(&mut self, user_data: u64) {
        self.0.set_user_data(user_data);
    }

    fn should_early_out(&self) -> bool {
        self.0.should_early_out()
    }
}

impl CharacterCollideShapeCollector for UserData<'_, '_> {
    fn set_other_character(&mut self, other: Option<&Arc<CharacterHandle>>) {
        self.0.set_user_data(other.map_or(0, |other| other.get_id().get_value().into()));
    }
}

impl CharacterVirtual {
    /// Collides `shape` as if the character is at this position, with the world and with other characters. For the hits
    /// of a character the collector gets its ID in [`set_user_data`](CollisionCollector::set_user_data).
    pub fn check_collision(
        &self,
        system: &PhysicsSystem,
        position: RVec3,
        rotation: Quat,
        movement_direction: Vec3,
        max_separation_distance: f32,
        shape: &Shape,
        base_offset: RVec3,
        collector: &mut CollideShapeCollector,
        filters: &CharacterFilters,
    ) {
        self.collide(
            system,
            position,
            rotation,
            movement_direction,
            max_separation_distance,
            shape,
            base_offset,
            &mut UserData(collector),
            filters,
        );
    }

    fn collide(
        &self,
        system: &PhysicsSystem,
        position: RVec3,
        rotation: Quat,
        movement_direction: Vec3,
        max_separation_distance: f32,
        shape: &Shape,
        base_offset: RVec3,
        collector: &mut dyn CharacterCollideShapeCollector,
        filters: &CharacterFilters,
    ) {
        let transform = self.get_center_of_mass_transform_at(position, rotation, shape);
        let mut settings = CollideShapeSettings {
            back_face_mode: self.back_face_mode,
            max_separation_distance: self.character_padding + max_separation_distance,
            ..Default::default()
        };
        settings.base.active_edge_movement_direction = movement_direction;
        settings.base.active_edge_mode = EActiveEdgeMode::CollideOnlyWithActive;
        let body_filter = IgnoreSingleBodyFilterChained { body_id: self.inner_body_id, filter: filters.body };

        let query = system.get_narrow_phase_query();
        let collide_shape = if self.enhanced_internal_edge_removal {
            NarrowPhaseQuery::collide_shape_with_internal_edge_removal
        } else {
            NarrowPhaseQuery::collide_shape
        };
        collide_shape(
            &query,
            shape,
            Vec3::one(),
            transform,
            &settings,
            base_offset,
            collector,
            filters.broad_phase_layer,
            filters.object_layer,
            &body_filter,
            filters.shape,
        );

        if let Some(characters) = &self.character_vs_character {
            collector.set_context(None);
            characters.collide_character(self, transform, &settings, base_offset, collector);
        }
    }

    /// Replaces `contacts` by those of `shape` at this position, sorted, with the padding taken from the distances.
    #[doc(hidden)]
    pub fn get_contacts_at_position(
        &mut self,
        system: &PhysicsSystem,
        position: RVec3,
        movement_direction: Vec3,
        shape: &Shape,
        contacts: &mut Vec<CharacterContact>,
        filters: &CharacterFilters,
    ) {
        contacts.clear();
        // The base offset is the position of the character, not `position`
        let max_hits_exceeded = {
            let hits = HitContext::new(system, self, self.position, f32::MAX);
            let mut collector = ContactCollector { hits, contacts: &mut *contacts, max_hits_exceeded: false };
            self.collide(
                system,
                position,
                self.rotation,
                movement_direction,
                self.predictive_contact_distance,
                shape,
                self.position,
                &mut collector,
                filters,
            );
            collector.max_hits_exceeded
        };

        // The order of the broad phase is not deterministic
        quick_sort(contacts, |a, b| {
            let order = |c: &CharacterContact| (c.key.body_b, c.key.character_id_b, c.key.sub_shape_id_b.get_value());
            order(a) < order(b)
        });
        self.max_hits_exceeded = max_hits_exceeded;

        for c in contacts {
            c.distance -= self.character_padding;
            if let Some(other) = &c.character_b {
                c.distance -= other.get_state().character_padding;
            }
        }
    }

    /// Removes penetrating contacts with one body that have opposite normals.
    #[doc(hidden)]
    pub fn remove_conflicting_contacts(
        &self,
        contacts: &mut Vec<CharacterContact>,
        ignored_contacts: &mut Vec<ContactKey>,
    ) {
        // The distances are without the padding
        let min_required_penetration = 1.25 * self.character_padding;
        let penetrates = |c: &CharacterContact| c.distance <= -min_required_penetration;

        let mut i = 0;
        'outer: while i < contacts.len() {
            if penetrates(&contacts[i]) {
                let mut j = i + 1;
                while j < contacts.len() {
                    let (a, b) = (&contacts[i], &contacts[j]);
                    if a.key.is_same_body(&b.key) && penetrates(b) && a.contact_normal.dot(b.contact_normal) < 0.0 {
                        // The contact with less penetration goes
                        if a.distance < b.distance {
                            ignored_contacts.push(contacts.remove(j).key);
                            continue;
                        }
                        ignored_contacts.push(contacts.remove(i).key);
                        continue 'outer;
                    }
                    j += 1;
                }
            }
            i += 1;
        }
    }
}
