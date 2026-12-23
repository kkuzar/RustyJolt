// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::{Quat, RVec3, Vec3};

impl CharacterVirtual {
    /// Changes the shape, unless it would be deeper in the world than `max_penetration_depth`; `f32::MAX` does not test.
    pub fn set_shape(
        &mut self,
        system: &PhysicsSystem,
        shape: &Shape,
        max_penetration_depth: f32,
        filters: &CharacterFilters,
    ) -> bool {
        if shape.ptr_eq(&self.base.shape) {
            return true;
        }
        if max_penetration_depth < f32::MAX {
            let movement_direction = self.linear_velocity.normalized_or(Vec3::zero());
            let mut contacts = Vec::new();
            self.get_contacts_at_position(system, self.position, movement_direction, shape, &mut contacts, filters);
            if contacts.iter().any(|c| c.distance < -max_penetration_depth && !c.is_sensor_b) {
                return false;
            }
            // Before the shape changes, so the listener still sees the old one
            self.store_active_contacts(system, contacts);
        }
        self.base.shape = shape.clone();
        self.publish();
        true
    }

    /// Changes the shape of the inner body.
    pub fn set_inner_body_shape(&self, system: &PhysicsSystem, shape: &Shape) {
        // Without a change of the mass this cannot fail
        system.get_body_interface().set_shape(self.inner_body_id, shape.clone(), false, EActivation::DontActivate).ok();
    }

    fn update_inner_body_transform(&self, system: &PhysicsSystem) {
        if !self.inner_body_id.is_invalid() {
            let position = self.get_inner_body_position();
            let bodies = system.get_body_interface();
            bodies.set_position_and_rotation(self.inner_body_id, position, self.rotation, EActivation::DontActivate);
        }
    }

    /// Moves the character and its inner body.
    pub fn set_position(&mut self, system: &PhysicsSystem, position: RVec3) {
        self.position = position;
        self.publish();
        self.update_inner_body_transform(system);
    }

    /// Rotates the character and its inner body.
    pub fn set_rotation(&mut self, system: &PhysicsSystem, rotation: Quat) {
        self.rotation = rotation;
        self.publish();
        self.update_inner_body_transform(system);
    }

    /// Sets the offset of the shape and moves the inner body.
    pub fn set_shape_offset(&mut self, system: &PhysicsSystem, shape_offset: Vec3) {
        self.shape_offset = shape_offset;
        self.publish();
        self.update_inner_body_transform(system);
    }

    /// Sets the user data, also of the inner body.
    pub fn set_user_data(&mut self, system: &PhysicsSystem, user_data: u64) {
        self.user_data = user_data;
        self.publish();
        if !self.inner_body_id.is_invalid() {
            system.get_body_interface().set_user_data(self.inner_body_id, user_data);
        }
    }
}
