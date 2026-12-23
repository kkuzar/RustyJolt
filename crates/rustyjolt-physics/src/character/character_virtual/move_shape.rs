// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use rustyjolt_math::{RVec3, Vec3};

/// What [`CharacterVirtual::move_shape`] moves. C++ passes a reference, which can be the position of the character.
#[doc(hidden)]
pub enum MoveTarget<'a> {
    /// The character: a listener sees each iteration, and the contacts become the active ones.
    Own,
    /// Another position, without a change of the character.
    Other(&'a mut RVec3),
}

impl CharacterVirtual {
    /// Moves with `velocity` for `delta_time` and slides along what it hits.
    #[doc(hidden)]
    pub fn move_shape(
        &mut self,
        system: &PhysicsSystem,
        target: MoveTarget,
        velocity: Vec3,
        delta_time: f32,
        filters: &CharacterFilters,
    ) {
        todo!()
    }

    /// The desired velocity without the part that pushes against a slope that is too steep.
    pub fn cancel_velocity_towards_steep_slopes(&self, desired_velocity: Vec3) -> Vec3 {
        todo!()
    }
}
