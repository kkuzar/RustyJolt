// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use rustyjolt_math::Vec3;

impl CharacterVirtual {
    /// Moves the character with its linear velocity. The velocity does not change: add gravity before the call.
    pub fn update(&mut self, system: &PhysicsSystem, delta_time: f32, gravity: Vec3, filters: &CharacterFilters) {
        todo!()
    }

    /// Finds the contacts again, for example after a change of the position.
    pub fn refresh_contacts(&mut self, system: &PhysicsSystem, filters: &CharacterFilters) {
        todo!()
    }
}
