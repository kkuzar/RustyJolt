// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Bodies with increasing gravity factor.
#[derive(Default)]
pub struct GravityFactorTest;

impl Sample for GravityFactorTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let box_shape = Shape::from(BoxShape::new(Vec3::new(2.0, 2.0, 2.0), DEFAULT_CONVEX_RADIUS, None)?);

        // Bodies with increasing gravity fraction
        for i in 0..=10 {
            let position = RVec3::new(Real::from(-50.0 + i as f32 * 10.0), 25.0, 0.0);
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let mut settings = BodyCreationSettings::new(box_shape.clone(), position, Quat::identity(), motion, layer);
            settings.gravity_factor = 0.1 * i as f32;
            let id = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
            context.set_body_label(id, format!("Gravity: {:.1}", settings.gravity_factor));
        }
        Ok(())
    }
}
