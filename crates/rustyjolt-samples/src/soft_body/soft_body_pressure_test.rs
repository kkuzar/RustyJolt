// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_creator::{create_sphere, sphere_attributes};
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;

/// Spheres with increasing pressure.
#[derive(Default)]
pub struct SoftBodyPressureTest;

impl Sample for SoftBodyPressureTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Bodies with increasing pressure
        let settings = Arc::new(create_sphere(2.0, 10, 20, EBendType::None, sphere_attributes())?);
        let mut sphere = SoftBodyCreationSettings::new(settings, RVec3::zero(), Quat::identity(), layers::MOVING);

        for i in 0..=10 {
            sphere.position = RVec3::new(Real::from(-50.0 + i as f32 * 10.0), 10.0, 0.0);
            sphere.pressure = 1000.0 * i as f32;
            let id = context.body_interface().create_and_add_soft_body(&sphere, EActivation::Activate)?;

            context.set_body_label(id, format!("Pressure: {}", sphere.pressure));
        }
        Ok(())
    }
}
