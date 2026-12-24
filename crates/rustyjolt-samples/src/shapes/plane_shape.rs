// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_geometry::Plane;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// Shapes fall on a plane.
#[derive(Default)]
pub struct PlaneShapeTest;

impl Sample for PlaneShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Create a plane as floor
        let plane = Plane::new(Vec3::new(0.1, 1.0, 0.0).normalized(), 1.0);
        let plane_shape = PlaneShape::new(plane, None, 100.0)?;
        let (rotation, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        let settings = BodyCreationSettings::new(plane_shape, RVec3::zero(), rotation, motion, layer);
        context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;

        // Add some shapes
        let sphere = Shape::from(SphereShape::new(0.5, None)?);
        let box_shape = Shape::from(BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?);
        for (shape, x) in [(sphere, 0.0), (box_shape, 2.0)] {
            let (position, motion) = (RVec3::new(x, 1.0, 0.0), EMotionType::Dynamic);
            let settings = BodyCreationSettings::new(shape, position, rotation, motion, layers::MOVING);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        }
        Ok(())
    }
}
