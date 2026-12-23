// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::add_constraint;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// Boxes on springs with different lengths, frequencies and damping.
#[derive(Default)]
pub struct SpringTest;

impl Sample for SpringTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        // Top fixed body
        let position = RVec3::new(0.0, 75.0, 0.0);
        let shape = BoxShape::new(Vec3::new(100.0, 1.0, 1.0), DEFAULT_CONVEX_RADIUS, None)?;
        let (identity, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        let top = BodyCreationSettings::new(shape, position, identity, motion, layer);
        let top = bodies.create_and_add_body(&top, EActivation::DontActivate)?;

        // A box on a spring, which starts to oscillate from 5 below the attachment point
        let add = |x: f32, length: f32, frequency: f32, damping: Option<f32>| -> Result<(), Error> {
            // Create body
            let attachment_point = position + Vec3::new(x, 0.0, 0.0);
            let body_position = attachment_point - Vec3::new(0.0, length, 0.0);
            let shape = BoxShape::new(Vec3::replicate(0.75), DEFAULT_CONVEX_RADIUS, None)?;
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let mut body = BodyCreationSettings::new(shape, body_position, identity, motion, layer);
            body.angular_damping = 0.0;
            body.linear_damping = 0.0;
            let body = bodies.create_and_add_body(&body, EActivation::Activate)?;

            // Attach spring
            let mut settings = DistanceConstraintSettings::default();
            settings.point1 = attachment_point;
            settings.point2 = body_position;
            settings.limits_spring_settings.frequency = frequency;
            if let Some(damping) = damping {
                settings.limits_spring_settings.damping = damping;
            }
            add_constraint(context, &settings, top, body);

            // Move the body up so that it can start oscillating
            let up = attachment_point - Vec3::new(0.0, 5.0, 0.0);
            bodies.set_position_and_rotation(body, up, identity, EActivation::DontActivate);
            Ok(())
        };

        // Bodies attached with spring with different string lengths, same frequency and no damping
        for i in 0..10 {
            add(-100.0 + i as f32 * 5.0, 10.0 + i as f32 * 2.5, 0.33, None)?;
        }

        // Bodies attached with spring with different frequency and no damping
        for i in 0..10 {
            add(-25.0 + i as f32 * 5.0, 25.0, 0.1 + 0.1 * i as f32, None)?;
        }

        // Bodies attached with spring with same spring length, same frequency and different damping
        for i in 0..10 {
            add(50.0 + i as f32 * 5.0, 25.0, 0.33, Some((1.0 / 9.0) * i as f32))?;
        }
        Ok(())
    }
}
