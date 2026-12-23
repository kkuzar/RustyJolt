// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// The Dzhanibekov effect.
#[derive(Default)]
pub struct GyroscopicForceTest;

impl Sample for GyroscopicForceTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let mut compound = StaticCompoundShapeSettings::default();
        let bar = Shape::from(BoxShape::new(Vec3::new(0.5, 5.0, 0.5), DEFAULT_CONVEX_RADIUS, None)?);
        compound.base.add_shape(Vec3::zero(), Quat::identity(), bar, 0);
        let arm = Shape::from(BoxShape::new(Vec3::new(1.0, 0.5, 0.5), DEFAULT_CONVEX_RADIUS, None)?);
        compound.base.add_shape(Vec3::new(1.5, 0.0, 0.0), Quat::identity(), arm, 0);

        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let position = RVec3::new(0.0, 10.0, 0.0);
        let mut settings =
            BodyCreationSettings::with_shape_settings(Arc::new(compound), position, Quat::identity(), motion, layer);
        settings.linear_damping = 0.0;
        settings.angular_damping = 0.0;
        settings.angular_velocity = Vec3::new(10.0, 1.0, 0.0);
        settings.gravity_factor = 0.0;
        let id = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        context.set_body_label(id, "Gyroscopic force off");

        settings.position += RVec3::new(10.0, 0.0, 0.0);
        settings.apply_gyroscopic_force = true;
        let id = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        context.set_body_label(id, "Gyroscopic force on");
        Ok(())
    }
}
