// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]
#![allow(clippy::ptr_arg)] // The vectors change when the bodies are there

use crate::*;
use rustyjolt_geometry::Plane;
use rustyjolt_math::Vec3;

/// A plane that limits the movement of a character. C++ calls it `CharacterVirtual::Constraint`.
#[doc(hidden)]
#[derive(Clone, Copy)]
pub struct CharacterConstraint {
    /// The index of the contact, where C++ has a pointer.
    pub contact: usize,
    /// The time of impact, negative when it penetrates.
    pub toi: f32,
    /// The velocity on the normal, negative when they separate.
    pub projected_velocity: f32,
    /// The velocity of the contact, with a correction for a penetration.
    pub linear_velocity: Vec3,
    /// How far the character can move, around the origin.
    pub plane: Plane,
    /// If it is for a slope that is too steep.
    pub is_steep_slope: bool,
}

impl CharacterVirtual {
    /// Adds the planes of the contacts to `constraints`.
    #[doc(hidden)]
    pub fn determine_constraints(
        &self,
        contacts: &[CharacterContact],
        delta_time: f32,
        constraints: &mut Vec<CharacterConstraint>,
    ) {
        todo!()
    }

    /// Calls the listener and pushes the body. False when the contact must be ignored.
    #[doc(hidden)]
    pub fn handle_contact(
        &mut self,
        system: &PhysicsSystem,
        velocity: Vec3,
        contact: &mut CharacterContact,
        delta_time: f32,
    ) -> bool {
        todo!()
    }

    /// Slides along the planes. Returns the time that was simulated and the displacement.
    #[doc(hidden)]
    pub fn solve_constraints(
        &mut self,
        system: &PhysicsSystem,
        velocity: Vec3,
        delta_time: f32,
        time_remaining: f32,
        contacts: &mut [CharacterContact],
        constraints: &mut [CharacterConstraint],
        ignored_contacts: &mut Vec<ContactKey>,
    ) -> (f32, Vec3) {
        todo!()
    }
}
