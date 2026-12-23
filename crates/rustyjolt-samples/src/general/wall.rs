// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// A large wall of boxes.
#[derive(Default)]
pub struct WallTest;

impl Sample for WallTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let box_shape = Shape::from(BoxShape::new(Vec3::new(1.0, 1.0, 1.0), DEFAULT_CONVEX_RADIUS, None)?);

        // Wall
        for i in 0..10_i32 {
            for j in i / 2..50 - (i + 1) / 2 {
                let x = -50.0 + j as f32 * 2.0 + if (i & 1) != 0 { 1.0 } else { 0.0 };
                let position = RVec3::new(Real::from(x), Real::from(1.0 + i as f32 * 3.0), 0.0);
                let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                let settings = BodyCreationSettings::new(box_shape.clone(), position, Quat::identity(), motion, layer);
                context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
            }
        }
        Ok(())
    }
}
