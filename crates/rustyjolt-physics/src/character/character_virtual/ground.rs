// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use rustyjolt_math::{RVec3, Vec3};

impl CharacterVirtual {
    /// Finds the ground in the active contacts.
    #[doc(hidden)]
    pub fn update_supporting_contact(&mut self, system: &PhysicsSystem, skip_contact_velocity_check: bool) {
        todo!()
    }

    /// Makes these the active contacts and finds the ground.
    #[doc(hidden)]
    pub fn store_active_contacts(&mut self, system: &PhysicsSystem, contacts: Vec<CharacterContact>) {
        todo!()
    }

    /// The velocity of the character on ground that turns.
    #[doc(hidden)]
    pub fn calculate_character_ground_velocity(
        &self,
        center_of_mass: RVec3,
        linear_velocity: Vec3,
        angular_velocity: Vec3,
        delta_time: f32,
    ) -> Vec3 {
        todo!()
    }

    /// Reads the velocity of the ground body again.
    pub fn update_ground_velocity(&mut self, system: &PhysicsSystem) {
        todo!()
    }

    /// Moves to a contact that a sweep found.
    #[doc(hidden)]
    pub fn move_to_contact(
        &mut self,
        system: &PhysicsSystem,
        position: RVec3,
        contact: &CharacterContact,
        filters: &CharacterFilters,
    ) {
        todo!()
    }
}
