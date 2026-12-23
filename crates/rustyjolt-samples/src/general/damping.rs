// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Bodies with increasing damping.
#[derive(Default)]
pub struct DampingTest;

impl Sample for DampingTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let sphere = Shape::from(SphereShape::new(2.0, None)?);

        // Bodies with increasing damping
        for angular in [false, true] {
            for i in 0..=10 {
                let z = if angular { -90.0 } else { -80.0 };
                let position = RVec3::new(Real::from(-50.0 + i as f32 * 10.0), 2.0, z);
                let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                let mut settings = BodyCreationSettings::new(sphere.clone(), position, Quat::identity(), motion, layer);
                let damping = 0.1 * i as f32;
                let label = if angular {
                    (settings.linear_damping, settings.angular_damping) = (0.0, damping);
                    settings.angular_velocity = Vec3::new(0.0, 10.0, 0.0);
                    "Angular"
                } else {
                    (settings.linear_damping, settings.angular_damping) = (damping, 0.0);
                    settings.linear_velocity = Vec3::new(0.0, 0.0, 10.0);
                    "Linear"
                };
                let id = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
                context.set_body_label(id, format!("{label} damping: {damping:.1}"));
            }
        }
        Ok(())
    }
}
