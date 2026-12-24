// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;

/// Cubes with and without 'update position' and 'make rotation identity'.
#[derive(Default)]
pub struct SoftBodyUpdatePositionTest;

impl Sample for SoftBodyUpdatePositionTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Bodies with various settings for 'make rotation identity' and 'update position'
        let mut sphere = SoftBodyCreationSettings::new(
            Arc::new(SoftBodySharedSettings::create_cube(5, 0.5)?),
            RVec3::zero(),
            Quat::rotation(Vec3::replicate(1.0 / 3.0_f32.sqrt()), 0.25 * JPH_PI),
            layers::MOVING,
        );

        for update_position in 0..2 {
            for make_rotation_identity in 0..2 {
                sphere.position = RVec3::new(
                    Real::from(update_position as f32 * 10.0),
                    10.0,
                    Real::from(make_rotation_identity as f32 * 10.0),
                );
                sphere.update_position = update_position != 0;
                sphere.make_rotation_identity = make_rotation_identity != 0;
                let id = context.body_interface().create_and_add_soft_body(&sphere, EActivation::Activate)?;

                let on = |value| if value != 0 { "On" } else { "Off" };
                context.set_body_label(
                    id,
                    format!(
                        "UpdatePosition: {}\nMakeRotationIdentity: {}",
                        on(update_position),
                        on(make_rotation_identity)
                    ),
                );
            }
        }
        Ok(())
    }
}
