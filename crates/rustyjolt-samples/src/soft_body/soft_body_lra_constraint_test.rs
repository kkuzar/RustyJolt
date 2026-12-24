// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_creator::create_cloth;
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Color, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;

const NUM_VERTICES_X: u32 = 10;
const NUM_VERTICES_Z: u32 = 50;
const VERTEX_SPACING: f32 = 0.5;

/// Hanging cloths without and with long range attachments.
#[derive(Default)]
pub struct SoftBodyLRAConstraintTest;

impl Sample for SoftBodyLRAConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        context.create_floor(200.0)?;

        for i in 0..2 {
            let inv_mass = |_, z| if z == 0 { 0.0 } else { 1.0 };
            let perturbation = |_, _| Vec3::zero();

            // Soften the edges a bit so that the effect of the LRA constraints is more visible
            let va = VertexAttributes {
                compliance: 1.0e-3,
                shear_compliance: 1.0e-3,
                lra_type: if i == 0 { ELRAType::None } else { ELRAType::EuclideanDistance },
                ..Default::default()
            };

            let cloth_settings = create_cloth(
                NUM_VERTICES_X,
                NUM_VERTICES_Z,
                VERTEX_SPACING,
                inv_mass,
                perturbation,
                EBendType::None,
                va,
            )?;

            let position = RVec3::new(Real::from(-10.0 + i as f32 * 20.0), 25.0, 0.0);
            let settings = Arc::new(cloth_settings);
            let cloth = SoftBodyCreationSettings::new(settings, position, Quat::identity(), layers::MOVING);
            context.body_interface().create_and_add_soft_body(&cloth, EActivation::Activate)?;
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let z = Real::from(-0.5 * NUM_VERTICES_Z as f32 * VERTEX_SPACING);
        let renderer = &context.renderer;
        renderer.draw_text_3d(RVec3::new(-10.0, 26.0, z), "Without LRA constraints", Color::WHITE, 0.5);
        renderer.draw_text_3d(RVec3::new(10.0, 26.0, z), "With LRA constraints", Color::WHITE, 0.5);
    }
}
