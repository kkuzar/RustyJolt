// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// Scaled shapes with another center of mass.
#[derive(Default)]
pub struct ScaledOffsetCenterOfMassShapeTest;

impl Sample for ScaledOffsetCenterOfMassShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        let floor = context.create_floor(200.0)?;
        let bodies = context.body_interface();
        bodies.set_friction(floor, 1.0);

        let cylinder = CylinderShapeSettings::new(1.0, 0.1, DEFAULT_CONVEX_RADIUS, None).create()?;
        let top = OffsetCenterOfMassShapeSettings::new(Vec3::new(0.0, 1.0, 0.0), cylinder.clone()).create()?;
        let bottom = OffsetCenterOfMassShapeSettings::new(Vec3::new(0.0, -1.0, 0.0), cylinder.clone()).create()?;

        let rotation = Quat::rotation(Vec3::axis_z(), 0.4 * JPH_PI);
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);

        // Top, center and bottom heavy
        for (shape, x) in [(top, -5.0), (cylinder, 0.0), (bottom, 5.0)] {
            let shape = ScaledShape::new(shape, Vec3::new(2.0, 1.0, 2.0))?;
            let settings = BodyCreationSettings::new(shape, RVec3::new(x, 5.0, 0.0), rotation, motion, layer);
            let body = bodies.create_body(&settings)?;
            bodies.set_friction(body, 1.0);
            bodies.add_body(body, EActivation::Activate)?;
        }

        let add = |shape: Shape, x| {
            let position = RVec3::new(x, 5.0, -15.0);
            let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
            bodies.create_and_add_body(&settings, EActivation::Activate)
        };
        let offset = Vec3::new(0.0, 0.0, 5.0);

        // Scaled sphere with offset center of mass
        let scaled = ScaledShape::new(SphereShape::new(1.0, None)?.into(), Vec3::replicate(2.0))?;
        add(OffsetCenterOfMassShapeSettings::new(offset, Shape::from(scaled)).create()?, 0.0)?;

        // Sphere with offset center of mass that is scaled
        let sphere = Shape::from(SphereShape::new(1.0, None)?);
        let offset_sphere = OffsetCenterOfMassShapeSettings::new(offset, sphere).create()?;
        add(ScaledShape::new(offset_sphere, Vec3::replicate(2.0))?.into(), 5.0)?;
        Ok(())
    }
}
