// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::Vec3;

impl CharacterVirtual {
    /// Moves the character with its linear velocity. The velocity does not change: add gravity before the call.
    pub fn update(&mut self, system: &PhysicsSystem, delta_time: f32, gravity: Vec3, filters: &CharacterFilters) {
        if delta_time <= 0.0 {
            return;
        }
        #[cfg(feature = "debug-renderer")]
        self.draw_supporting_volume();
        self.tracked(|character| character.move_and_push(system, delta_time, gravity, filters));
    }

    fn move_and_push(&mut self, system: &PhysicsSystem, delta_time: f32, gravity: Vec3, filters: &CharacterFilters) {
        // To find the ground velocity later
        self.last_delta_time = delta_time;

        self.move_shape(system, MoveTarget::Own, self.linear_velocity, delta_time, filters);
        self.update_supporting_contact(system, false);
        // The inner body follows
        self.set_position(system, self.position);

        // Gravity pushes the ground: P = M g dt
        let ground = self.base.ground_body_id;
        if !ground.is_invalid() && self.mass > 0.0 {
            let normal_dot_gravity = self.base.ground_normal.dot(gravity);
            if normal_dot_gravity < 0.0 {
                let impulse = -(self.mass * normal_dot_gravity / gravity.length() * delta_time) * gravity;
                system.get_body_interface().add_impulse_at(ground, impulse, self.base.ground_position);
            }
        }
    }

    /// Finds the contacts again, for example after a change of the position.
    pub fn refresh_contacts(&mut self, system: &PhysicsSystem, filters: &CharacterFilters) {
        let movement_direction = self.linear_velocity.normalized_or(Vec3::zero());
        let shape = self.base.shape.clone();
        let mut contacts = Vec::new();
        self.get_contacts_at_position(system, self.position, movement_direction, &shape, &mut contacts, filters);
        self.store_active_contacts(system, contacts);
    }
}
