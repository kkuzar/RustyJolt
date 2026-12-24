// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::step_world::{CCDBody, Step, StepWorld};
use crate::{EBodyType, EMotionQuality};
use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_math::{square, std_min};
use std::sync::PoisonError;

/// The number of bodies that a job takes at once.
pub const BATCH_SIZE: u32 = 64;

/// The job that prepares the next jobs.
pub fn pre_integrate_velocity(world: &StepWorld, step: &Step) {
    let active_bodies = world.active_bodies();
    if active_bodies.get_num_active_ccd_bodies() > 0 {
        let map = (0..active_bodies.len(EBodyType::RigidBody)).map(|_| AtomicU32::new(Step::NO_CCD_BODY)).collect();
        assert!(step.active_body_to_ccd_body.set(map).is_ok());
    }
    if let Some(splitter) = step.splitter.get() {
        splitter.prepare_for_solve_positions();
    }
}

/// The job that moves the bodies and collects those for continuous collision detection.
pub fn integrate_velocity(world: &StepWorld, step: &Step) {
    let (bodies, settings, delta_time) = (world.bodies(), &world.options.settings, world.step_delta_time);
    // The list does not change now
    let num_active_bodies = world.active_bodies().len(EBodyType::RigidBody);
    // Those of a batch, with their places in the list of active bodies
    let mut found = Vec::with_capacity(BATCH_SIZE as usize);
    while let Some(batch) = step.integrate_velocity_read.take(BATCH_SIZE, num_active_bodies) {
        for i in batch {
            // Symplectic Euler: x1' = x1 + h * v1' uses the new velocity
            let body = bodies.get_step(world.active_bodies().get(EBodyType::RigidBody, i).get_index());
            if body.is_dynamic() {
                body.clamp_linear_velocity();
                body.clamp_angular_velocity();
            }

            // Also a body that is cast rotates first. So a long thin body that hits something far from its center of mass
            // can turn away from the contact. With the rotation at the end it would find the same collision in each step
            // and stay there. A cast does not find collisions from the rotation in either case.
            body.add_rotation_step(body.get_angular_velocity() * delta_time);

            let delta_position = body.get_linear_velocity() * delta_time;
            // Nothing stops a kinematic body, and sensors are not supported
            if body.get_motion_quality() == EMotionQuality::LinearCast && body.is_dynamic() && !body.is_sensor() {
                let inner_radius = body.get_shape().get_inner_radius();
                debug_assert!(inner_radius > 0.0, "a shape without inner radius cannot have the quality `LinearCast`");
                let linear_cast_threshold_sq = square(settings.linear_cast_threshold * inner_radius);
                if delta_position.length_sq() > linear_cast_threshold_sq {
                    let max_penetration =
                        std_min(settings.penetration_slop, settings.linear_cast_max_penetration * inner_radius);
                    let ccd_body =
                        CCDBody::new(body.get_id(), delta_position, linear_cast_threshold_sq, max_penetration);
                    found.push((i, ccd_body));
                    continue;
                }
            }
            body.add_position_step(delta_position);
        }

        if !found.is_empty() {
            // One lock for the batch: with one for each body, the threads mostly wait for each other
            let mut ccd_bodies = step.ccd_bodies.write().unwrap_or_else(PoisonError::into_inner);
            let map = step.active_body_to_ccd_body.get().expect("the bodies are in the number of these bodies");
            for (i, ccd_body) in found.drain(..) {
                map[i as usize].store(ccd_bodies.len() as u32, Relaxed);
                ccd_bodies.push(ccd_body);
            }
        }
    }
}
