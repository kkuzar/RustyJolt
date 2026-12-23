// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Color, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Bodies with increasing restitution.
#[derive(Default)]
pub struct RestitutionTest;

impl Sample for RestitutionTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let sphere = Shape::from(SphereShape::new(2.0, None)?);
        let box_shape = Shape::from(BoxShape::new(Vec3::replicate(2.0), DEFAULT_CONVEX_RADIUS, None)?);
        for (shape, z) in [(sphere, -20.0), (box_shape, 20.0)] {
            for i in 0..=10 {
                let position = RVec3::new(Real::from(-50.0 + i as f32 * 10.0), 20.0, z);
                let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                let mut settings = BodyCreationSettings::new(shape.clone(), position, Quat::identity(), motion, layer);
                settings.restitution = 0.1 * i as f32;
                settings.linear_damping = 0.0;
                let id = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
                context.set_body_label(id, format!("Restitution: {:.1}", settings.restitution));
            }
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        // Draw a line to show the initial height of the bodies
        for z in [-20.0, 20.0] {
            context.renderer.draw_line(RVec3::new(-55.0, 20.0, z), RVec3::new(55.0, 20.0, z), Color::GREEN);
        }
    }
}
