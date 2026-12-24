// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::add_constraint;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Pairs of boxes on a pulley.
#[derive(Default)]
pub struct PulleyConstraintTest;

impl Sample for PulleyConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        // Variation 0: Max length (rope)
        // Variation 1: Fixed length (rigid rod)
        // Variation 2: Min/max length
        // Variation 3: With ratio (block and tackle)
        for variation in 0..4 {
            let add = |x| -> Result<(RVec3, BodyID), Error> {
                let position = RVec3::new(x, 10.0, Real::from(-10.0 * variation as f32));
                let shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?;
                let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
                Ok((position, bodies.create_and_add_body(&settings, EActivation::Activate)?))
            };
            let (position1, body1) = add(-10.0)?;
            let (position2, body2) = add(10.0)?;

            let mut settings = PulleyConstraintSettings::default();
            settings.body_point1 = position1 + Vec3::new(0.0, 0.5, 0.0); // Connect at the top of the block
            settings.body_point2 = position2 + Vec3::new(0.0, 0.5, 0.0);
            settings.fixed_point1 = settings.body_point1 + Vec3::new(0.0, 10.0, 0.0);
            settings.fixed_point2 = settings.body_point2 + Vec3::new(0.0, 10.0, 0.0);

            match variation {
                // Can't extend but can contract
                0 => {}

                // Fixed size
                1 => (settings.min_length, settings.max_length) = (-1.0, -1.0),

                // With range
                2 => (settings.min_length, settings.max_length) = (18.0, 22.0),

                // With ratio
                _ => settings.ratio = 4.0,
            }

            add_constraint(context, &settings, body1, body2);
        }
        Ok(())
    }
}
