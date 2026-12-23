// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Bodies that fall at an angle on a box.
#[derive(Default)]
pub struct ContactManifoldTest;

impl Sample for ContactManifoldTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let big_box = Shape::from(BoxShape::new(Vec3::new(4.0, 4.0, 4.0), 0.0, None)?);
        let capsule = Shape::from(CapsuleShape::new(5.0, 2.0, None)?);
        let long_box = Shape::from(BoxShape::new(Vec3::new(2.0, 7.0, 2.0), DEFAULT_CONVEX_RADIUS, None)?);

        for i in 0..3 {
            for j in 0..2 {
                // Create a box
                let x = Real::from(-20.0 + i as f32 * 10.0);
                let position = RVec3::new(x, 4.0, Real::from(-20.0 + j as f32 * 40.0));
                let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
                let settings = BodyCreationSettings::new(big_box.clone(), position, Quat::identity(), motion, layer);
                context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;

                // Place a dynamic body on it
                let shape = if j == 0 { capsule.clone() } else { long_box.clone() };
                let position = RVec3::new(x, 12.0, Real::from(-5.0 + i as f32 * 5.0 - 20.0 + j as f32 * 40.0));
                let rotation =
                    Quat::rotation(Vec3::axis_y(), 0.1 * JPH_PI) * Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI);
                let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                let settings = BodyCreationSettings::new(shape, position, rotation, motion, layer);
                context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
            }
        }
        Ok(())
    }
}
