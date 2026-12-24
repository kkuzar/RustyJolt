// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::*;
#[cfg(feature = "debug-renderer")]
use rustyjolt_math::Color;
use rustyjolt_math::{Vec3, cos, degrees_to_radians, std_max};

/// The settings of [`CharacterVirtual::extended_update`].
#[derive(Clone, Copy, Debug)]
pub struct ExtendedUpdateSettings {
    /// See [`CharacterVirtual::stick_to_floor`]; zero turns it off.
    pub stick_to_floor_step_down: Vec3,
    /// See [`CharacterVirtual::walk_stairs`]; zero turns it off.
    pub walk_stairs_step_up: Vec3,
    /// The shortest step forward. The direction is that of the velocity.
    pub walk_stairs_min_step_forward: f32,
    /// The length of the second step forward that tests the floor.
    pub walk_stairs_step_forward_test: f32,
    /// The cosine of the largest angle to turn that test towards the contact normal.
    pub walk_stairs_cos_angle_forward_contact: f32,
    /// Added to the step down.
    pub walk_stairs_step_down_extra: Vec3,
}

impl Default for ExtendedUpdateSettings {
    fn default() -> Self {
        Self {
            stick_to_floor_step_down: Vec3::new(0.0, -0.5, 0.0),
            walk_stairs_step_up: Vec3::new(0.0, 0.4, 0.0),
            walk_stairs_min_step_forward: 0.02,
            walk_stairs_step_forward_test: 0.15,
            walk_stairs_cos_angle_forward_contact: cos(degrees_to_radians(75.0)),
            walk_stairs_step_down_extra: Vec3::zero(),
        }
    }
}

impl CharacterVirtual {
    /// If [`walk_stairs`](Self::walk_stairs) can help: supported and pushing into a slope that is too steep.
    pub fn can_walk_stairs(&self, linear_velocity: Vec3) -> bool {
        if !self.is_supported() {
            return false;
        }
        let up = self.base.up;
        let horizontal_velocity = linear_velocity - linear_velocity.dot(up) * up;
        if horizontal_velocity.is_near_zero(1.0e-6) {
            return false;
        }
        self.steep_contacts(horizontal_velocity).next().is_some()
    }

    /// The contacts with a slope that is too steep and that `velocity` pushes into.
    fn steep_contacts(&self, velocity: Vec3) -> impl Iterator<Item = &CharacterContact> {
        self.active_contacts.iter().filter(move |c| {
            c.had_collision
                && !c.was_discarded
                && c.surface_normal.dot(velocity - c.linear_velocity) < 0.0
                && self.is_slope_too_steep(c.surface_normal)
        })
    }

    /// Steps up, forward and down. False when there is no step to stand on; then nothing moved.
    pub fn walk_stairs(
        &mut self,
        system: &PhysicsSystem,
        delta_time: f32,
        step_up: Vec3,
        step_forward: Vec3,
        step_forward_test: Vec3,
        step_down_extra: Vec3,
        filters: &CharacterFilters,
    ) -> bool {
        self.tracked(|character| {
            character.try_walk_stairs(
                system,
                delta_time,
                step_up,
                step_forward,
                step_forward_test,
                step_down_extra,
                filters,
            )
        })
    }

    fn try_walk_stairs(
        &mut self,
        system: &PhysicsSystem,
        delta_time: f32,
        step_up: Vec3,
        step_forward: Vec3,
        step_forward_test: Vec3,
        step_down_extra: Vec3,
        filters: &CharacterFilters,
    ) -> bool {
        // A sweep, which ignores the padding and the contacts at the start at the sides, so that moving up is easier
        let mut up = step_up;
        if let Some(contact) = self.validate_movement(system, self.position, up, &[], filters) {
            if contact.fraction < 1.0e-6 {
                return false;
            }
            up *= contact.fraction;
        }
        let up_position = self.position + up;
        #[cfg(feature = "debug-renderer")]
        self.draw_stairs_sweep(self.position, up_position, Color::WHITE);

        // Before `move_shape`, which can change the contacts through the listener
        let character_velocity = step_forward / delta_time;
        let steep_normals: Vec<Vec3> = self.steep_contacts(character_velocity).map(|c| c.surface_normal).collect();
        if steep_normals.is_empty() {
            return false;
        }

        let mut new_position = up_position;
        self.move_shape(system, MoveTarget::Other(&mut new_position), character_velocity, delta_time, filters);
        let horizontal_movement = Vec3::from(new_position - up_position);
        let horizontal_movement_sq = horizontal_movement.length_sq();
        if horizontal_movement_sq < 1.0e-8 {
            return false;
        }

        // Without progress towards a steep slope we only slid along it, and the step would add speed
        let step_forward_length = step_forward.length();
        let step_forward_normalized = step_forward / step_forward_length;
        let made_progress = steep_normals.iter().any(|&normal| {
            let mut direction = normal.dot(self.base.up) * self.base.up - normal;
            let length = direction.length();
            if length <= 1.0e-6 {
                return false;
            }
            direction /= length;
            // Less than 45 degrees from forward, and at least 5% of the movement
            #[expect(clippy::approx_constant)] // The number of C++, not the cosine of 45 degrees
            let cos_45 = 0.707107;
            direction.dot(step_forward_normalized) > cos_45
                && direction.dot(horizontal_movement) > 0.05 * step_forward_length
        });
        if !made_progress {
            return false;
        }

        #[cfg(feature = "debug-renderer")]
        self.draw_stairs_sweep(up_position, new_position, Color::WHITE);

        // Down by what we went up, and the extra
        let down = -up + step_down_extra;
        let Some(contact) = self.get_first_contact_for_sweep(system, new_position, down, &[], filters) else {
            return false;
        };
        let final_position = new_position + contact.fraction * down;
        #[cfg(feature = "debug-renderer")]
        self.draw_stairs_down(new_position, final_position, &contact, Color::WHITE);

        let mut surface_normal = contact.surface_normal;
        if self.is_slope_too_steep(surface_normal) {
            // We can have hit the edge of a step, so test the floor further along
            if step_forward_test.is_near_zero(1.0e-12) {
                return false;
            }
            let mut test_position = up_position;
            let velocity = step_forward_test / delta_time;
            self.move_shape(system, MoveTarget::Other(&mut test_position), velocity, delta_time, filters);
            if Vec3::from(test_position - up_position).length_sq() <= horizontal_movement_sq + 1.0e-8 {
                return false;
            }
            #[cfg(feature = "debug-renderer")]
            self.draw_stairs_sweep(up_position, test_position, Color::CYAN);
            let Some(test_contact) = self.get_first_contact_for_sweep(system, test_position, down, &[], filters) else {
                return false;
            };
            #[cfg(feature = "debug-renderer")]
            {
                let end = test_position + test_contact.fraction * down;
                self.draw_stairs_down(test_position, end, &test_contact, Color::CYAN);
            }
            surface_normal = test_contact.surface_normal;
            if self.is_slope_too_steep(surface_normal) {
                return false;
            }
        }

        // Without height the step is pointless
        if Vec3::from(final_position - self.position).dot(surface_normal) < 1.0e-4 {
            return false;
        }

        self.move_to_contact(system, final_position, &contact, filters);

        // Also when the contact is steep: the test forward found a floor that is not
        self.base.ground_state = EGroundState::OnGround;
        true
    }

    /// Moves down to the floor. False when there is none within `step_down`.
    pub fn stick_to_floor(&mut self, system: &PhysicsSystem, step_down: Vec3, filters: &CharacterFilters) -> bool {
        self.tracked(|character| {
            let position = character.position;
            let Some(contact) = character.get_first_contact_for_sweep(system, position, step_down, &[], filters) else {
                return false;
            };
            let new_position = character.position + contact.fraction * step_down;
            #[cfg(feature = "debug-renderer")]
            character.draw_stick_to_floor(new_position);
            character.move_to_contact(system, new_position, &contact, filters);
            true
        })
    }

    /// [`update`](Self::update) with stick to floor and walk stairs.
    pub fn extended_update(
        &mut self,
        system: &PhysicsSystem,
        delta_time: f32,
        gravity: Vec3,
        settings: &ExtendedUpdateSettings,
        filters: &CharacterFilters,
    ) {
        self.tracked(|character| {
            let desired_velocity = character.linear_velocity;
            character.set_linear_velocity(character.cancel_velocity_towards_steep_slopes(desired_velocity));
            let old_position = character.position;
            let mut ground_to_air = character.is_supported();

            character.update(system, delta_time, gravity, filters);

            if character.is_supported() {
                ground_to_air = false;
            }
            let up = character.base.up;

            if ground_to_air && !settings.stick_to_floor_step_down.is_near_zero(1.0e-12) {
                // Not when we move up
                let velocity = Vec3::from(character.position - old_position).dot(up) / delta_time;
                if velocity <= 1.0e-6 {
                    character.stick_to_floor(system, settings.stick_to_floor_step_down, filters);
                }
            }

            if settings.walk_stairs_step_up.is_near_zero(1.0e-12) {
                return;
            }
            let mut desired_step = desired_velocity * delta_time;
            desired_step -= desired_step.dot(up) * up;
            let desired_length = desired_step.length();
            if desired_length <= 0.0 || desired_length.is_nan() {
                return;
            }
            let mut achieved_step = Vec3::from(character.position - old_position);
            achieved_step -= achieved_step.dot(up) * up;

            // Only in the desired direction, so that sliding down does not count
            let forward = desired_step / desired_length;
            achieved_step = std_max(0.0, achieved_step.dot(forward)) * forward;
            let achieved_length = achieved_step.length();

            let too_short = achieved_length + 1.0e-4 < desired_length;
            if !too_short || !character.can_walk_stairs(desired_velocity) {
                return;
            }

            // Towards the contact that opposes us most, so that stairs can be climbed at an angle
            let mut direction = forward;
            let mut max_dot = settings.walk_stairs_cos_angle_forward_contact;
            for c in character.steep_contacts(desired_velocity) {
                let mut test = c.surface_normal.dot(up) * up - c.surface_normal;
                let length = test.length();
                if length > 1.0e-6 {
                    test /= length;
                    let dot = test.dot(forward);
                    if dot > max_dot {
                        direction = test;
                        max_dot = dot;
                    }
                }
            }

            // Not too short, else a high frame rate never reaches the top of a step
            let step_forward =
                direction * std_max(settings.walk_stairs_min_step_forward, desired_length - achieved_length);
            character.walk_stairs(
                system,
                delta_time,
                settings.walk_stairs_step_up,
                step_forward,
                direction * settings.walk_stairs_step_forward_test,
                settings.walk_stairs_step_down_extra,
                filters,
            );
        });
    }
}
