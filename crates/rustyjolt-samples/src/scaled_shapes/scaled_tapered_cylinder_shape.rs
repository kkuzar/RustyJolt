// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// Scaled tapered cylinders.
#[derive(Default)]
pub struct ScaledTaperedCylinderShapeTest;

impl Sample for ScaledTaperedCylinderShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let add = |shape: Shape, position| {
            let (rotation, motion, layer) = (Quat::identity(), EMotionType::Dynamic, layers::MOVING);
            let settings = BodyCreationSettings::new(shape, position, rotation, motion, layer);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)
        };

        let shape = TaperedCylinderShapeSettings::new(2.0, 0.75, 1.25, DEFAULT_CONVEX_RADIUS, None).create()?;
        add(shape.clone(), RVec3::new(-20.0, 10.0, 0.0))?;

        for (scale, x) in [
            (Vec3::replicate(0.25), -10.0),
            (Vec3::new(0.25, 0.5, 0.25), 0.0),
            (Vec3::new(-1.5, -0.5, 1.5), 10.0),
            (Vec3::new(-0.25, 1.5, 0.25), 20.0),
        ] {
            add(ScaledShape::new(shape.clone(), scale)?.into(), RVec3::new(x, 10.0, 0.0))?;
        }
        Ok(())
    }
}
