// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Cylinders that fall on each side, and two towers of them.
#[derive(Default)]
pub struct CylinderShapeTest;

impl Sample for CylinderShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let add = |shape: &Shape, position, rotation| {
            let settings =
                BodyCreationSettings::new(shape.clone(), position, rotation, EMotionType::Dynamic, layers::MOVING);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)
        };

        // Cylinder on flat part
        let big_cylinder = Shape::from(CylinderShape::new(2.5, 2.0, DEFAULT_CONVEX_RADIUS, None)?);
        add(&big_cylinder, RVec3::new(0.0, 10.0, 0.0), Quat::identity())?;

        // Cylinder on round part
        add(&big_cylinder, RVec3::new(10.0, 10.0, 0.0), Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI))?;

        // Tower of cylinders
        let long_cylinder = Shape::from(CylinderShape::new(5.0, 1.0, DEFAULT_CONVEX_RADIUS, None)?);
        for i in 0..10 {
            for j in 0..2 {
                let (position, rotation) = if i & 1 != 0 {
                    let x = -4.0 + 8.0 * j as f32;
                    let position = RVec3::new(Real::from(x), Real::from(2.0 + 3.0 * i as f32), -20.0);
                    (position, Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI))
                } else {
                    let z = -20.0 - 4.0 + 8.0 * j as f32;
                    let position = RVec3::new(0.0, Real::from(2.0 + 3.0 * i as f32), Real::from(z));
                    (position, Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI))
                };
                add(&long_cylinder, position, rotation)?;
            }
        }

        // Tower of thin cylinders
        let thin_cylinder = Shape::from(CylinderShape::new(0.1, 5.0, DEFAULT_CONVEX_RADIUS, None)?);
        for i in 0..10 {
            add(&thin_cylinder, RVec3::new(20.0, Real::from(10.0 - 1.0 * i as f32), 0.0), Quat::identity())?;
        }
        Ok(())
    }
}
