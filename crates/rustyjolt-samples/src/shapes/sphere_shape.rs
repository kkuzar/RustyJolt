// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Spheres of several sizes, and a tower of them.
#[derive(Default)]
pub struct SphereShapeTest;

impl Sample for SphereShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let add = |shape: &Shape, position, rotation| {
            let settings =
                BodyCreationSettings::new(shape.clone(), position, rotation, EMotionType::Dynamic, layers::MOVING);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)
        };

        // Create different sized spheres
        for (radius, z) in [(1.0, 0.0), (2.0, 10.0), (0.5, 20.0)] {
            add(&Shape::from(SphereShape::new(radius, None)?), RVec3::new(0.0, 10.0, z), Quat::identity())?;
        }

        // Tower of spheres
        for i in 0..10 {
            let position = RVec3::new(10.0, Real::from(10.0 + 1.5 * i as f32), 0.0);
            let rotation = Quat::rotation(Vec3::axis_z(), 0.25 * JPH_PI);
            add(&Shape::from(SphereShape::new(0.5, None)?), position, rotation)?;
        }
        Ok(())
    }
}
