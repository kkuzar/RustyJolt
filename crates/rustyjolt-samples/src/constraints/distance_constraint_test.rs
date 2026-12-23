// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::add_constraint;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Chains of capsules with a distance between them.
#[derive(Default)]
pub struct DistanceConstraintTest;

impl Sample for DistanceConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        const HALF_CYLINDER_HEIGHT: f32 = 2.5;

        // Variation 0: Fixed distance
        // Variation 1: Min/max distance
        for variation in 0..2 {
            // Bodies attached through distance constraints
            let rotation = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI);
            let mut position = RVec3::new(0.0, 75.0, Real::from(10.0 * variation as f32));
            let capsule = || CapsuleShape::new(HALF_CYLINDER_HEIGHT, 1.0, None);
            let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
            let top = BodyCreationSettings::new(capsule()?, position, rotation, motion, layer);
            let mut prev = bodies.create_and_add_body(&top, EActivation::DontActivate)?;

            for _ in 1..15 {
                position += Vec3::new(5.0 + 2.0 * HALF_CYLINDER_HEIGHT, 0.0, 0.0);

                let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                let segment = BodyCreationSettings::new(capsule()?, position, rotation, motion, layer);
                let segment = bodies.create_and_add_body(&segment, EActivation::Activate)?;

                let mut settings = DistanceConstraintSettings {
                    point1: position - Vec3::new(5.0 + HALF_CYLINDER_HEIGHT, 0.0, 0.0),
                    point2: position - Vec3::new(HALF_CYLINDER_HEIGHT, 0.0, 0.0),
                    ..Default::default()
                };
                if variation == 1 {
                    // Default distance is 5, override min/max range
                    settings.min_distance = 4.0;
                    settings.max_distance = 8.0;
                }
                add_constraint(context, &settings, prev, segment);

                prev = segment;
            }
        }
        Ok(())
    }
}
