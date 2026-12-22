// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::step_world::{Step, StepWorld};
use crate::EBodyType;

/// The number of bodies that a job takes at once.
pub const BATCH_SIZE: u32 = 64;

/// The job that applies gravity, forces and damping. Bodies that the step itself activates get no gravity in it.
pub fn apply_gravity(world: &StepWorld, step: &Step) {
    let (bodies, delta_time) = (world.bodies(), world.step_delta_time);
    while let Some(batch) = step.apply_gravity_read.take(BATCH_SIZE, step.num_active_bodies_at_step_start()) {
        for i in batch {
            let body = bodies.get_step(world.active_bodies().get(EBodyType::RigidBody, i).get_index());
            if body.is_dynamic() {
                let rotation = body.get_rotation();
                if body.get_apply_gyroscopic_force() {
                    body.apply_gyroscopic_force_internal(rotation, delta_time);
                }
                body.apply_force_torque_and_drag_internal(rotation, world.options.gravity, delta_time);
            }
        }
    }
}
