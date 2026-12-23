// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// A body without collision.
#[derive(Default)]
pub struct EmptyShapeTest;

impl Sample for EmptyShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Empty shape
        let (position, motion) = (RVec3::new(0.0, 10.0, 0.0), EMotionType::Dynamic);
        let shape = EmptyShape::new(Vec3::zero())?;
        let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layers::MOVING);
        context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        Ok(())
    }
}
