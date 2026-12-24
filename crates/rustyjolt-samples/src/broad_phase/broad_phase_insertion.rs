// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::broad_phase_cast_ray::{cast, draw_hits, draw_ray, ray};
use super::broad_phase_test::BroadPhaseTest;
use crate::random::{Random, uniform_int};
use crate::{Error, PreUpdateParams, Sample, SampleContext};
use rustyjolt_geometry::ray_aabox_hits_direction;
use rustyjolt_math::{Quat, Vec3};
use rustyjolt_physics::*;

/// Test that adds/removes objects to/from the broadphase and casts a ray through the boxes to see if the collision
/// results are correct.
pub struct BroadPhaseInsertionTest {
    base: Option<(BroadPhaseTest, Vec<BodyID>)>,
    random: Random,
    current_body: usize,
    direction: i32,
}

impl Default for BroadPhaseInsertionTest {
    fn default() -> Self {
        Self { base: None, random: Random::default(), current_body: 0, direction: 1 }
    }
}

impl Sample for BroadPhaseInsertionTest {
    fn initialize(&mut self, _context: &mut SampleContext) -> Result<(), Error> {
        self.base = Some(BroadPhaseTest::new()?);
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let Some((base, body_vector)) = &self.base else { return };
        let (manager, broad_phase) = (&base.manager, &base.broad_phase);
        let max_bodies = manager.get_max_bodies() as usize;

        // Check if we need to change direction
        if self.direction == 1 && self.current_body >= max_bodies {
            self.direction = -1;
        }
        if self.direction == -1 && self.current_body == 0 {
            self.direction = 1;
        }

        let num_this_step = max_bodies / 10;

        if self.direction < 0 {
            self.current_body -= num_this_step;
        }

        // Randomly move bodies around
        if self.current_body > 0 {
            const NUM_BODIES_TO_MOVE: usize = 100;
            let mut bodies_to_move = Vec::with_capacity(NUM_BODIES_TO_MOVE);
            for _ in 0..NUM_BODIES_TO_MOVE {
                let index = uniform_int(&mut self.random, 0, self.current_body as i32 - 1);
                let id = body_vector[index as usize];
                let Some(mut lock) = manager.body_lock_interface().write(id) else { continue };
                let mut body = lock.body();
                debug_assert!(body.as_ref().is_in_broad_phase());
                let translation = self.random.range(1.0, 5.0);
                let random = &mut self.random;
                let position = body.as_ref().get_position() + translation * Vec3::random(|| random.bits());
                body.set_position_and_rotation_internal(position, Quat::identity(), true);
                bodies_to_move.push(id);
            }
            broad_phase.notify_bodies_aabb_changed(&mut bodies_to_move, true);
        }

        // Create batch of bodies
        let mut bodies_to_add_or_remove = body_vector[self.current_body..][..num_this_step].to_vec();

        // Add/remove them
        if self.direction == 1 {
            let ids = &mut bodies_to_add_or_remove[..];
            // Prepare and abort
            let add_state = broad_phase.add_bodies_prepare(ids).unwrap_or_else(|e| panic!("{e:?}"));
            broad_phase.add_bodies_abort(ids, add_state);

            // Prepare and add
            let add_state = broad_phase.add_bodies_prepare(ids).unwrap_or_else(|e| panic!("{e:?}"));
            broad_phase.add_bodies_finalize(ids, add_state).unwrap_or_else(|e| panic!("{e:?}"));
        } else {
            broad_phase.remove_bodies(&mut bodies_to_add_or_remove);
        }

        // Raycast before update. C++ also prints the number of hits before and after
        let ray = ray();
        let results_before = cast(broad_phase, &ray);

        // Draw results
        draw_ray(context, &ray);
        draw_hits(context, &ray, &results_before);

        // Update the broadphase
        broad_phase.optimize().unwrap_or_else(|e| panic!("{e:?}"));

        // Raycast after update
        let results_after = cast(broad_phase, &ray);

        // Before update we may have some false hits, check that there are less hits after update than before
        assert!(results_after.len() <= results_before.len(), "After has more hits than before");
        for after in &results_after {
            let found = results_before.iter().any(|before| before.body_id == after.body_id);
            assert!(found, "Result after not found in result before");
        }

        // Validate with brute force approach
        for &id in body_vector {
            let Some(lock) = manager.body_lock_interface().read(id) else { continue };
            let body = lock.body();
            let found = results_after.iter().any(|r| r.body_id == id);
            let hits = body.is_in_broad_phase()
                && ray_aabox_hits_direction(ray.origin, ray.direction, &body.get_world_space_bounds());
            assert!(found == hits, "Ray and brute force differ");
        }

        if self.direction > 0 {
            self.current_body += num_this_step;
        }
    }

    fn post_physics_update(&mut self, context: &mut SampleContext, _delta_time: f32) {
        if let Some((base, _)) = &self.base {
            base.draw(context);
        }
    }
}
