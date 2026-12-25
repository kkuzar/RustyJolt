// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::step_world::{Step, StepWorld};
use crate::{BodyID, ECanSleep};
use rustyjolt_math::Vec3;

/// Bodies that go to sleep, collected to lock the list of active bodies less often.
#[derive(Default)]
pub struct BodiesToSleep {
    bodies: Vec<BodyID>,
    /// Memory for the bodies of an island.
    island: Vec<BodyID>,
}

impl BodiesToSleep {
    const SIZE: usize = 512;
    /// A larger island goes to sleep at once.
    const MAX_BODIES_TO_PUT_IN_BUFFER: usize = 128;

    /// Puts all bodies to sleep. Call it at the end of the job.
    pub fn flush(&mut self, world: &StepWorld) {
        world.active_bodies().deactivate(world.bodies().arrays(), &self.bodies);
        self.bodies.clear();
    }

    /// C++ calls it `PutToSleep`.
    fn put_island_to_sleep(&mut self, world: &StepWorld) {
        if self.island.len() > Self::MAX_BODIES_TO_PUT_IN_BUFFER {
            world.active_bodies().deactivate(world.bodies().arrays(), &self.island);
        } else {
            if self.bodies.len() + self.island.len() > Self::SIZE {
                self.flush(world);
            }
            self.bodies.extend_from_slice(&self.island);
        }
    }
}

/// After the last position iteration of an island: updates the bounding boxes, and finds out if the island can sleep.
pub fn check_sleep_and_update_bounds(world: &StepWorld, step: &Step, island: u32, to_sleep: &mut BodiesToSleep) {
    // C++ ends these before it calls the broad phase
    profile!(if step.is_last { "Check Sleeping" } else { "Update Bounds" });
    let (bodies, settings) = (world.bodies(), &world.options.settings);
    // Only the last step looks at sleep and resets the forces, which each step uses
    let mut all_can_sleep = step.is_last && settings.allow_sleeping;
    let max_movement = settings.point_velocity_sleep_threshold * settings.time_before_sleep;
    to_sleep.island.clear();
    for &index in step.islands().bodies(island) {
        let body = bodies.get_step(index);
        to_sleep.island.push(body.get_id());
        body.calculate_world_space_bounds_internal();
        if step.is_last {
            // Each body needs this call, also after one that cannot sleep
            let can_sleep =
                body.update_sleep_state_internal(world.step_delta_time, max_movement, settings.time_before_sleep);
            all_can_sleep &= can_sleep == ECanSleep::CanSleep;
            // Also for a kinematic body, which can have a force from the time when it was dynamic
            bodies.arrays().set_force(index, Vec3::zero());
            bodies.arrays().set_torque(index, Vec3::zero());
        }
    }
    if all_can_sleep {
        to_sleep.put_island_to_sleep(world);
    }
    // The last, because it sorts the IDs
    world.shared.broad_phase.notify_bodies_aabb_changed(&mut to_sleep.island, false);
}
