// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_creator::{cloth_attributes, create_cloth};
use crate::{Error, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;

/// A cloth on a sphere, with a radius around each vertex.
pub struct SoftBodyVertexRadiusTest {
    vertex_radius: f32,
}

impl Default for SoftBodyVertexRadiusTest {
    fn default() -> Self {
        Self { vertex_radius: 0.01 }
    }
}

impl Sample for SoftBodyVertexRadiusTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        // Create sphere
        let shape = SphereShape::new(2.0, None)?;
        let (identity, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        let sphere = BodyCreationSettings::new(shape, RVec3::zero(), identity, motion, layer);
        bodies.create_and_add_body(&sphere, EActivation::DontActivate)?;

        // Create cloth with specified vertex radius
        let flat = |_, _| Vec3::zero();
        let settings = create_cloth(30, 30, 0.5, |_, _| 1.0, flat, EBendType::None, cloth_attributes())?;
        let mut cloth = SoftBodyCreationSettings::new(
            Arc::new(settings),
            RVec3::new(0.0, 5.0, 0.0),
            Quat::rotation(Vec3::axis_y(), 0.25 * JPH_PI),
            layers::MOVING,
        );
        cloth.vertex_radius = self.vertex_radius;
        bodies.create_and_add_soft_body(&cloth, EActivation::Activate)?;
        Ok(())
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let radius = Value::Float { value: &mut self.vertex_radius, min: 0.0, max: 0.5, step: 0.01 };
        vec![Setting { name: "Vertex Radius".into(), value: radius, restart: false }]
    }
}
