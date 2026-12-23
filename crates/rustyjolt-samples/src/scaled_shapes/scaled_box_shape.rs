// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// Scaled boxes.
#[derive(Default)]
pub struct ScaledBoxShapeTest;

impl Sample for ScaledBoxShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let add = |shape: Shape, position| {
            let (rotation, motion, layer) = (Quat::identity(), EMotionType::Dynamic, layers::MOVING);
            let settings = BodyCreationSettings::new(shape, position, rotation, motion, layer);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)
        };

        let shape = Shape::from(BoxShape::new(Vec3::new(3.0, 2.0, 1.5), DEFAULT_CONVEX_RADIUS, None)?);
        add(shape.clone(), RVec3::new(-30.0, 10.0, 0.0))?;

        for (scale, x) in [
            (Vec3::replicate(0.25), -20.0),
            (Vec3::replicate(2.0), -10.0),
            (Vec3::new(0.25, 0.5, 1.5), 0.0),
            (Vec3::new(-0.25, 0.5, -1.5), 10.0),
            (Vec3::new(-0.25, 0.5, 1.5), 20.0),
        ] {
            add(ScaledShape::new(shape.clone(), scale)?.into(), RVec3::new(x, 10.0, 0.0))?;
        }
        Ok(())
    }
}
