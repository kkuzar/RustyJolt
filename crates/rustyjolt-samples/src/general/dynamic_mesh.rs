// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::shape_creator::create_torus_mesh;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Shows how to create a dynamic mesh shape.
#[derive(Default)]
pub struct DynamicMeshTest;

impl Sample for DynamicMeshTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        const TORUS_RADIUS: f32 = 3.0;
        const TUBE_RADIUS: f32 = 1.0;

        // Create torus
        let mesh_shape = create_torus_mesh(TORUS_RADIUS, TUBE_RADIUS, 16, 16)?;
        let (rotation, motion, layer) = (Quat::identity(), EMotionType::Dynamic, layers::MOVING);
        let position = RVec3::new(0.0, 10.0, 0.0);
        let mut settings = BodyCreationSettings::new(mesh_shape, position, rotation, motion, layer);

        // Mesh cannot calculate its mass, we must provide it
        settings.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
        let size = 2.0 * Vec3::new(TORUS_RADIUS, TUBE_RADIUS, TORUS_RADIUS);
        settings.mass_properties_override.set_mass_and_inertia_of_solid_box(size, 1000.0);
        context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;

        // Wall of blocks
        let box_shape = Shape::from(BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?);
        for i in 0..7 {
            for j in i / 2..7 - (i + 1) / 2 {
                let x = -3.5 + j as f32 * 1.0 + if i & 1 != 0 { 0.5 } else { 0.0 };
                let position = RVec3::new(Real::from(x), Real::from(0.5 + i as f32 * 1.0), 0.0);
                let wall = BodyCreationSettings::new(box_shape.clone(), position, rotation, motion, layer);
                context.body_interface().create_and_add_body(&wall, EActivation::Activate)?;
            }
        }
        Ok(())
    }
}
