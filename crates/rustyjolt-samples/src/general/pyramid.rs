// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// A large pyramid of boxes.
#[derive(Default)]
pub struct PyramidTest;

impl Sample for PyramidTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        const BOX_SIZE: f32 = 2.0;
        const BOX_SEPARATION: f32 = 0.5;
        const HALF_BOX_SIZE: f32 = 0.5 * BOX_SIZE;
        const PYRAMID_HEIGHT: i32 = 15;

        let box_shape = Shape::from(BoxShape::new(Vec3::replicate(HALF_BOX_SIZE), DEFAULT_CONVEX_RADIUS, None)?);

        // Pyramid
        for i in 0..PYRAMID_HEIGHT {
            let offset = if (i & 1) != 0 { HALF_BOX_SIZE } else { 0.0 };
            let place = |j: i32| Real::from(-PYRAMID_HEIGHT as f32 + BOX_SIZE * j as f32 + offset);
            for j in i / 2..PYRAMID_HEIGHT - (i + 1) / 2 {
                for k in i / 2..PYRAMID_HEIGHT - (i + 1) / 2 {
                    let y = Real::from(1.0 + (BOX_SIZE + BOX_SEPARATION) * i as f32);
                    let position = RVec3::new(place(j), y, place(k));
                    let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                    let settings =
                        BodyCreationSettings::new(box_shape.clone(), position, Quat::identity(), motion, layer);
                    context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
                }
            }
        }
        Ok(())
    }
}
