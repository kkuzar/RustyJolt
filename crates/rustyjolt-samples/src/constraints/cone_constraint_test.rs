// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, chain_filter, group};
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3, degrees_to_radians};
use rustyjolt_physics::*;

/// Chains of capsules with a limit on the angle between them.
#[derive(Default)]
pub struct ConeConstraintTest;

impl Sample for ConeConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        const HALF_CYLINDER_HEIGHT: f32 = 2.5;
        const CHAIN_LENGTH: u32 = 5;

        let filter = chain_filter(CHAIN_LENGTH);

        // Bodies attached through cone constraints
        for j in 0..2 {
            let mut prev = None;

            let rotation = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI);
            let mut position = RVec3::new(0.0, 20.0, Real::from(10.0 * j as f32));
            for i in 0..CHAIN_LENGTH {
                position += Vec3::new(2.0 * HALF_CYLINDER_HEIGHT, 0.0, 0.0);
                let (motion, layer) = if i == 0 {
                    (EMotionType::Static, layers::NON_MOVING)
                } else {
                    (EMotionType::Dynamic, layers::MOVING)
                };
                let shape = CapsuleShape::new(HALF_CYLINDER_HEIGHT, 1.0, None)?;
                let twisted = Quat::rotation(Vec3::axis_x(), 0.25 * JPH_PI * i as f32) * rotation;
                let mut segment = BodyCreationSettings::new(shape, position, twisted, motion, layer);
                segment.collision_group = group(&filter, j, i);
                let segment = bodies.create_and_add_body(&segment, EActivation::Activate)?;

                if let Some(prev) = prev {
                    let mut settings = ConeConstraintSettings::default();
                    settings.point1 = position + Vec3::new(-HALF_CYLINDER_HEIGHT, 0.0, 0.0);
                    settings.point2 = settings.point1;
                    (settings.twist_axis1, settings.twist_axis2) = (Vec3::axis_x(), Vec3::axis_x());
                    settings.half_cone_angle = if j == 0 { 0.0 } else { degrees_to_radians(20.0) };
                    add_constraint(context, &settings, prev, segment);
                }

                prev = Some(segment);
            }
        }
        Ok(())
    }
}
