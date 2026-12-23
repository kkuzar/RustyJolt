// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Tapered cylinders and cones, and a tower of them.
#[derive(Default)]
pub struct TaperedCylinderShapeTest;

impl Sample for TaperedCylinderShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let add = |shape: &Shape, position, rotation| {
            let settings =
                BodyCreationSettings::new(shape.clone(), position, rotation, EMotionType::Dynamic, layers::MOVING);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)
        };

        let tapered = |half_height, top, bottom, convex_radius| {
            TaperedCylinderShapeSettings::new(half_height, top, bottom, convex_radius, None).create()
        };
        let big_taperedcylinder = tapered(2.0, 1.0, 3.0, DEFAULT_CONVEX_RADIUS)?;
        let big_taperedcylinder2 = tapered(2.0, 3.0, 1.0, DEFAULT_CONVEX_RADIUS)?;
        let side = Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI);

        // Tapered cylinder on large radius
        add(&big_taperedcylinder, RVec3::new(0.0, 10.0, 0.0), Quat::identity())?;

        // Tapered cylinder on small radius
        add(&big_taperedcylinder2, RVec3::new(10.0, 10.0, 0.0), Quat::identity())?;

        // Tapered cylinder on side
        add(&big_taperedcylinder, RVec3::new(20.0, 10.0, 0.0), side)?;

        let big_cone = tapered(2.0, 0.0, 3.0, 0.0)?;
        let big_cone2 = tapered(2.0, 3.0, 0.0, 0.0)?;

        // Cone on large radius
        add(&big_cone, RVec3::new(0.0, 10.0, 10.0), Quat::identity())?;

        // Cone on small radius
        add(&big_cone2, RVec3::new(10.0, 10.0, 10.0), Quat::identity())?;

        // Cone on side
        add(&big_cone, RVec3::new(20.0, 10.0, 10.0), side)?;

        let long_taperedcylinder = tapered(5.0, 0.5, 1.0, DEFAULT_CONVEX_RADIUS)?;

        // Tower of tapered cylinders
        for i in 0..10 {
            for j in 0..2 {
                let (position, rotation) = if i & 1 != 0 {
                    let x = -4.0 + 8.0 * j as f32;
                    let position = RVec3::new(Real::from(x), Real::from(2.0 + 3.0 * i as f32), -20.0);
                    (position, Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI + (j & 1) as f32 * JPH_PI))
                } else {
                    let z = -20.0 - 4.0 + 8.0 * j as f32;
                    let position = RVec3::new(0.0, Real::from(2.0 + 3.0 * i as f32), Real::from(z));
                    (position, Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI + (j & 1) as f32 * JPH_PI))
                };
                add(&long_taperedcylinder, position, rotation)?;
            }
        }
        Ok(())
    }
}
