// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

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
        mut target: MoveTarget,
        velocity: Vec3,
        delta_time: f32,
        filters: &CharacterFilters,
    ) {
        let movement_direction = velocity.normalized_or(Vec3::zero());
        let shape = self.base.shape.clone();
        let mut position = match &target {
            MoveTarget::Own => self.position,
            MoveTarget::Other(position) => **position,
        };
        let mut time_remaining = delta_time;
        let mut iteration = 0;
        while iteration < self.max_collision_iterations && time_remaining >= self.min_time_remaining {
            iteration += 1;

            let mut contacts = Vec::new();
            self.get_contacts_at_position(system, position, movement_direction, &shape, &mut contacts, filters);
            let mut ignored_contacts = Vec::new();
            self.remove_conflicting_contacts(&mut contacts, &mut ignored_contacts);
            let mut constraints = Vec::new();
            self.determine_constraints(&contacts, delta_time, &mut constraints);

            #[cfg(feature = "debug-renderer")]
            {
                let is_first_of_update = iteration == 1 && matches!(target, MoveTarget::Own);
                self.drawing.solver = is_first_of_update && self.draw_constraints(&contacts, &constraints);
            }

            let (mut time_simulated, mut displacement) = self.solve_constraints(
                system,
                velocity,
                delta_time,
                time_remaining,
                &mut contacts,
                &mut constraints,
                &mut ignored_contacts,
            );
            #[cfg(feature = "debug-renderer")]
            {
                self.drawing.solver = false; // `update_supporting_contact` uses the solver too
            }

            // Now that the colliding ones are marked, and before the listener sees the sweep
            if let MoveTarget::Own = target {
                self.active_contacts = contacts;
            }

            // A sweep tests that the path is free
            if let Some(contact) = self.validate_movement(system, position, displacement, &ignored_contacts, filters) {
                displacement *= contact.fraction;
                time_simulated *= contact.fraction;
            }

            position += displacement;
            match &mut target {
                MoveTarget::Own => {
                    self.position = position;
                    self.publish();
                }
                MoveTarget::Other(other) => **other = position,
            }
            time_remaining -= time_simulated;

            // No progress is possible
            if displacement.length_sq() < 1.0e-8 {
                break;
            }
        }
    }

    /// The desired velocity without the part that pushes against a slope that is too steep.
    pub fn cancel_velocity_towards_steep_slopes(&self, desired_velocity: Vec3) -> Vec3 {
        // `walk_stairs` can set `OnGround` although a contact is steep, so this test matters
        if matches!(self.base.ground_state, EGroundState::OnGround | EGroundState::InAir) {
            return desired_velocity;
        }
        let mut velocity = desired_velocity;
        for c in &self.active_contacts {
            if c.had_collision && !c.was_discarded && self.is_slope_too_steep(c.surface_normal) {
                // The horizontal part of the contact normal, which slides better than the surface normal
                let mut normal = c.contact_normal;
                normal -= normal.dot(self.base.up) * self.base.up;
                let length_sq = normal.length_sq();
                if length_sq > 1.0e-12 {
                    let dot = normal.dot(velocity);
                    if dot < 0.0 {
                        velocity -= (dot * normal) / length_sq;
                    }
                }
            }
        }
        velocity
    }
}
