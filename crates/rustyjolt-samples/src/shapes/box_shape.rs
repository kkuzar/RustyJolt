// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// Boxes of several sizes.
#[derive(Default)]
pub struct BoxShapeTest;

impl Sample for BoxShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let add = |shape: &Shape, position, rotation| {
            let settings =
                BodyCreationSettings::new(shape.clone(), position, rotation, EMotionType::Dynamic, layers::MOVING);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)
        };

        // Different sized boxes
        let rotation = |axis| Quat::rotation(axis, 0.25 * JPH_PI);
        for (half_extent, z, rotation) in [
            (Vec3::new(20.0, 1.0, 1.0), 0.0, Quat::identity()),
            (Vec3::new(2.0, 3.0, 4.0), 10.0, rotation(Vec3::axis_z())),
            (Vec3::new(0.5, 0.75, 1.0), 20.0, rotation(Vec3::axis_x()) * rotation(Vec3::axis_z())),
        ] {
            let shape = Shape::from(BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None)?);
            add(&shape, RVec3::new(0.0, 10.0, z), rotation)?;
        }
        Ok(())
    }
}
