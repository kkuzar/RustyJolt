// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::*;
use rustyjolt_math::{Quat, RMat44, RVec3, Vec3};

impl CharacterVirtual {
    /// Finds the ground in the active contacts.
    #[doc(hidden)]
    pub fn update_supporting_contact(&mut self, system: &PhysicsSystem, skip_contact_velocity_check: bool) {
        // Close contacts that we don't move away from collide. `move_shape` can have marked some already.
        for i in 0..self.active_contacts.len() {
            let c = &self.active_contacts[i];
            if !c.was_discarded
                && !c.had_collision
                && c.distance < self.collision_tolerance
                && (skip_contact_velocity_check
                    || c.surface_normal.dot(self.linear_velocity - c.linear_velocity) <= 1.0e-4)
            {
                let contact = c.clone();
                if self.validate_contact(&contact) {
                    self.contact_added(&contact, &mut CharacterContactSettings::default());
                    self.active_contacts[i].had_collision = true;
                } else {
                    self.active_contacts[i].was_discarded = true;
                }
            }
        }

        let inverse_transform = RMat44::inverse_rotation_translation(self.rotation, self.position);
        let (mut num_supported, mut num_sliding, mut num_average) = (0, 0, 0);
        let mut average_normal = Vec3::zero();
        let mut average_velocity = Vec3::zero();
        let mut supporting = None;
        let mut max_cos_angle = -f32::MAX;
        let mut deepest = None;
        let mut smallest_distance = f32::MAX;
        for c in self.active_contacts.iter().filter(|c| c.had_collision && !c.was_discarded) {
            let cos_angle = c.surface_normal.dot(self.base.up);
            if c.distance < smallest_distance {
                deepest = Some(c);
                smallest_distance = c.distance;
            }

            // A contact in front of the supporting volume cannot support
            let local_position = Vec3::from(inverse_transform * c.position);
            if self.base.get_supporting_volume().signed_distance(local_position) > 0.0 {
                continue;
            }
            if max_cos_angle < cos_angle {
                supporting = Some(c);
                max_cos_angle = cos_angle;
            }
            let is_supported = self.base.has_no_max_slope() || cos_angle >= self.base.get_cos_max_slope_angle();
            if is_supported {
                num_supported += 1;
            } else {
                num_sliding += 1;
            }

            // Average the normals below about 85 degrees
            if cos_angle >= 0.08 {
                average_normal += c.surface_normal;
                num_average += 1;
                if c.motion_type_b != EMotionType::Kinematic || !is_supported {
                    average_velocity += c.linear_velocity;
                } else {
                    // The velocity at our position, not at the contact, so that we follow the object
                    average_velocity += self.body_ground_velocity(system, c.key.body_b).unwrap_or(c.linear_velocity);
                }
            }
        }

        let best = supporting.or(deepest);
        let base = &mut self.base;
        (base.ground_normal, base.ground_velocity) = if num_average >= 1 {
            (average_normal.normalized(), average_velocity / num_average as f32)
        } else {
            best.map_or((Vec3::zero(), Vec3::zero()), |c| (c.surface_normal, c.linear_velocity))
        };
        if let Some(c) = best {
            base.ground_body_id = c.key.body_b;
            base.ground_sub_shape_id = c.key.sub_shape_id_b;
            base.ground_position = c.position;
            base.ground_material = c.material.clone();
            base.ground_user_data = c.user_data;
        } else {
            base.ground_body_id = BodyID::INVALID;
            base.ground_sub_shape_id = SubShapeID::default();
            base.ground_position = RVec3::zero();
            base.ground_material = default_physics_material().clone();
            base.ground_user_data = 0;
        }

        // C++ reads a null pointer here when no distance is below `FLT_MAX`
        let moves_up = deepest.is_some_and(|c| (self.linear_velocity - c.linear_velocity).dot(self.base.up) > 1.0e-4);
        self.base.ground_state = if num_supported > 0 {
            EGroundState::OnGround
        } else if num_sliding > 0 {
            // Sliding down between slopes can also support: see if the character moves when it falls
            if !moves_up && self.cannot_slide(system) { EGroundState::OnGround } else { EGroundState::OnSteepGround }
        } else if best.is_some() {
            EGroundState::NotSupported
        } else {
            EGroundState::InAir
        };
    }

    /// The displacement of a fall of 1 second against copies of the contacts, which can send callbacks and push bodies.
    fn cannot_slide(&mut self, system: &PhysicsSystem) -> bool {
        let mut contacts = self.active_contacts.clone();
        let mut constraints = Vec::new();
        self.determine_constraints(&contacts, self.last_delta_time, &mut constraints);
        let (time_simulated, displacement) =
            self.solve_constraints(system, -self.base.up, 1.0, 1.0, &mut contacts, &mut constraints, &mut Vec::new());
        let min_displacement = 0.6 * self.last_delta_time;
        time_simulated < 0.001 || displacement.length_sq() < min_displacement * min_displacement
    }

    /// The velocity of this body as ground, `None` when it is gone.
    fn body_ground_velocity(&self, system: &PhysicsSystem, id: BodyID) -> Option<Vec3> {
        let lock = system.get_body_lock_interface().read(id)?;
        let body = lock.body();
        if !body.is_in_broad_phase() {
            return None;
        }
        let (linear_velocity, angular_velocity) = self.get_adjusted_body_velocity(body);
        let center_of_mass = body.get_center_of_mass_position();
        Some(self.calculate_character_ground_velocity(
            center_of_mass,
            linear_velocity,
            angular_velocity,
            self.last_delta_time,
        ))
    }

    /// Replaces the active contacts, without callbacks. For the goldens.
    #[doc(hidden)]
    pub fn set_active_contacts(&mut self, contacts: Vec<CharacterContact>) {
        self.active_contacts = contacts;
    }

    /// Makes these the active contacts and finds the ground.
    #[doc(hidden)]
    pub fn store_active_contacts(&mut self, system: &PhysicsSystem, contacts: Vec<CharacterContact>) {
        self.start_tracking_contact_changes();
        self.set_active_contacts(contacts);
        self.update_supporting_contact(system, true);
        self.finish_tracking_contact_changes();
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
        let length_sq = angular_velocity.length_sq();
        if length_sq < 1.0e-12 {
            return linear_velocity;
        }
        let length = length_sq.sqrt();
        let rotation = Quat::rotation(angular_velocity / length, length * delta_time);
        let new_position = center_of_mass + rotation * Vec3::from(self.position - center_of_mass);
        linear_velocity + Vec3::from(new_position - self.position) / delta_time
    }

    /// Reads the velocity of the ground body again.
    pub fn update_ground_velocity(&mut self, system: &PhysicsSystem) {
        if let Some(velocity) = self.body_ground_velocity(system, self.base.ground_body_id) {
            self.base.ground_velocity = velocity;
        }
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
        self.set_position(system, position);
        self.contact_added(contact, &mut CharacterContactSettings::default());

        let movement_direction = self.linear_velocity.normalized_or(Vec3::zero());
        let shape = self.base.shape.clone();
        let mut contacts = Vec::new();
        self.get_contacts_at_position(system, self.position, movement_direction, &shape, &mut contacts, filters);

        // The contact must count as a collision
        let mut found = false;
        for c in contacts.iter_mut().filter(|c| c.key == contact.key) {
            c.had_collision = true;
            found = true;
        }
        if !found {
            contacts.push(CharacterContact { had_collision: true, ..contact.clone() });
        }

        self.store_active_contacts(system, contacts);
        debug_assert!(self.base.ground_state != EGroundState::InAir);

        // Again, as C++
        self.set_position(system, self.position);
    }
}
