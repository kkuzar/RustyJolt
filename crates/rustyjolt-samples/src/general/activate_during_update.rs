// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Sleeping boxes that wake up during the update.
#[derive(Default)]
pub struct ActivateDuringUpdateTest;

impl Sample for ActivateDuringUpdateTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        const NUM_BODIES: i32 = 3;
        let penetration_slop = context.system.get_physics_settings().penetration_slop;

        let shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?;
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let mut settings = BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), motion, layer);
        let bodies = context.body_interface();
        for (z, pushed, velocity) in [(0.0, 0, 500.0), (2.0, NUM_BODIES - 1, -500.0)] {
            for i in 0..NUM_BODIES {
                settings.position = RVec3::new(Real::from(i as f32 * (1.0 - penetration_slop)), 2.0, z);
                let body_id = bodies.create_and_add_body(&settings, EActivation::DontActivate)?;
                if i == pushed {
                    bodies.set_linear_velocity(body_id, Vec3::new(velocity, 0.0, 0.0));
                }
            }
        }
        Ok(())
    }
}
