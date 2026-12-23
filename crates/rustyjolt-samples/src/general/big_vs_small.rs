// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// A small box on a big triangle.
#[derive(Default)]
pub struct BigVsSmallTest;

impl Sample for BigVsSmallTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let (v1, v2, v3) = (Vec3::new(-100.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 100.0), Vec3::new(100.0, 0.0, -100.0));
        let mesh = Arc::new(MeshShapeSettings::new(&[Triangle::new(v1, v2, v3, 0, 0)], Vec::new()));
        let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
        let settings = BodyCreationSettings::with_shape_settings(mesh, RVec3::zero(), Quat::identity(), motion, layer);
        context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;

        let shape = BoxShape::new(Vec3::new(0.1, 0.1, 0.1), DEFAULT_CONVEX_RADIUS, None)?;
        let position = RVec3::new(0.0, 1.0, 0.0);
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
        settings.allow_sleeping = false;
        context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        Ok(())
    }
}
