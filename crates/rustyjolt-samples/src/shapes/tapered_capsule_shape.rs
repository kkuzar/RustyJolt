// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Tapered capsules that fall on each side, and a tower of them.
#[derive(Default)]
pub struct TaperedCapsuleShapeTest;

impl Sample for TaperedCapsuleShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let add = |shape: &Shape, position, rotation| {
            let settings =
                BodyCreationSettings::new(shape.clone(), position, rotation, EMotionType::Dynamic, layers::MOVING);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)
        };

        let big_taperedcapsule = TaperedCapsuleShapeSettings::new(2.0, 1.0, 3.0, None).create()?;
        let big_taperedcapsule2 = TaperedCapsuleShapeSettings::new(2.0, 3.0, 1.0, None).create()?;

        // Tapered capsule on outer sphere
        add(&big_taperedcapsule, RVec3::new(0.0, 10.0, 0.0), Quat::identity())?;

        // Tapered capsule on other outer sphere
        add(&big_taperedcapsule2, RVec3::new(10.0, 10.0, 0.0), Quat::identity())?;

        // Tapered capsule on side
        let side = Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI);
        add(&big_taperedcapsule, RVec3::new(20.0, 10.0, 0.0), side)?;

        let long_taperedcapsule = TaperedCapsuleShapeSettings::new(5.0, 0.5, 1.0, None).create()?;

        // Tower of tapered capsules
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
                add(&long_taperedcapsule, position, rotation)?;
            }
        }
        Ok(())
    }
}
