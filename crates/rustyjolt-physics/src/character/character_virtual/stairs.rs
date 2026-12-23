// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::*;
use rustyjolt_math::{Vec3, cos, degrees_to_radians};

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
        todo!()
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
        todo!()
    }

    /// Moves down to the floor. False when there is none within `step_down`.
    pub fn stick_to_floor(&mut self, system: &PhysicsSystem, step_down: Vec3, filters: &CharacterFilters) -> bool {
        todo!()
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
        todo!()
    }
}
