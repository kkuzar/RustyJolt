// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]
#![allow(clippy::ptr_arg)] // The vectors change when the bodies are there

use crate::*;
use rustyjolt_math::{Quat, RVec3, Vec3};

impl CharacterVirtual {
    /// Collides `shape` as if the character is at this position, with the world and with other characters.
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
        todo!()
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
        todo!()
    }

    /// Removes penetrating contacts with one body that have opposite normals.
    #[doc(hidden)]
    pub fn remove_conflicting_contacts(
        &self,
        contacts: &mut Vec<CharacterContact>,
        ignored_contacts: &mut Vec<ContactKey>,
    ) {
        todo!()
    }
}
