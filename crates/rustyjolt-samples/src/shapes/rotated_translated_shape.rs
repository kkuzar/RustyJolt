// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3, cos, degrees_to_radians, sin};
use rustyjolt_physics::*;

/// A cone that stands on its point.
#[derive(Default)]
pub struct RotatedTranslatedShapeTest;

impl Sample for RotatedTranslatedShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Create a cone centered on the origin with the point pointing upwards
        let mut points = vec![Vec3::new(0.0, 2.5, 0.0)];
        let mut a = 0.0;
        while a < degrees_to_radians(360.0) {
            points.push(Vec3::new(sin(a), -2.5, cos(a)));
            a += degrees_to_radians(36.0);
        }
        let convex_hull = ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None);

        // Offset and rotate so that the cone is upside down on its point
        let (offset, flip) = (Vec3::new(0.0, 2.5, 0.0), Quat::rotation(Vec3::axis_x(), JPH_PI));
        let rot_trans = RotatedTranslatedShapeSettings::new(offset, flip, convex_hull).create()?;

        // Place at 0 so that the point touches the floor
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let settings = BodyCreationSettings::new(rot_trans, RVec3::zero(), Quat::identity(), motion, layer);
        context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        Ok(())
    }
}
