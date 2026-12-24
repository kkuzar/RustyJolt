// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// A stack of boxes.
#[derive(Default)]
pub struct StackTest;

impl Sample for StackTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let box_shape = Shape::from(BoxShape::new(Vec3::new(0.5, 1.0, 2.0), DEFAULT_CONVEX_RADIUS, None)?);

        // Dynamic body stack
        for i in 0..10 {
            let rotation = if (i & 1) != 0 { Quat::rotation(Vec3::axis_y(), 0.5 * JPH_PI) } else { Quat::identity() };
            let position = RVec3::new(10.0, Real::from(1.0 + i as f32 * 2.1), 0.0);
            let settings =
                BodyCreationSettings::new(box_shape.clone(), position, rotation, EMotionType::Dynamic, layers::MOVING);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        }
        Ok(())
    }
}
