// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use rustyjolt_math::{RVec3, Vec3};

impl CharacterVirtual {
    /// The first contact of a sweep of the shape with its padding, also one at the start.
    #[doc(hidden)]
    pub fn get_first_contact_for_sweep(
        &self,
        system: &PhysicsSystem,
        position: RVec3,
        displacement: Vec3,
        ignored_contacts: &[ContactKey],
        filters: &CharacterFilters,
    ) -> Option<CharacterContact> {
        todo!()
    }

    /// The first contact that stops a movement, without those at the start. Its fraction keeps the padding away.
    #[doc(hidden)]
    pub fn validate_movement(
        &self,
        system: &PhysicsSystem,
        position: RVec3,
        displacement: Vec3,
        ignored_contacts: &[ContactKey],
        filters: &CharacterFilters,
    ) -> Option<CharacterContact> {
        todo!()
    }
}
