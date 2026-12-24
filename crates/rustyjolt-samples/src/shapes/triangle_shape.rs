// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// A box falls on a single triangle.
#[derive(Default)]
pub struct TriangleShapeTest;

impl Sample for TriangleShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Single triangle
        let (v1, v2, v3) = (Vec3::new(-10.0, -1.0, 0.0), Vec3::new(0.0, 1.0, 10.0), Vec3::new(10.0, -2.0, -10.0));
        let triangle_shape = TriangleShape::new(v1, v2, v3, 0.01, None)?;
        let (rotation, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        let settings = BodyCreationSettings::new(triangle_shape, RVec3::zero(), rotation, motion, layer);
        context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;

        // Create a box above the triangle
        let box_shape = BoxShape::new(Vec3::new(0.2, 0.2, 0.4), 0.01, None)?;
        let (position, motion) = (RVec3::new(0.0, 5.0, 0.0), EMotionType::Dynamic);
        let settings = BodyCreationSettings::new(box_shape, position, rotation, motion, layers::MOVING);
        context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        Ok(())
    }
}
