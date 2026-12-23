// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_creator::{create_cloth_with_fixated_corners, default_sphere};
use crate::{Error, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;

const SCENES: [&str; 2] = ["SpheresVsBoxes", "LargeCloth"];

/// Many soft bodies, or a soft body with many vertices.
#[derive(Default)]
pub struct SoftBodyStressTest {
    scene: usize,
}

impl Sample for SoftBodyStressTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let identity = Quat::identity();
        let dynamic_box = |half: f32, mass| -> Result<BodyCreationSettings, Error> {
            let shape = BoxShape::new(Vec3::replicate(half), DEFAULT_CONVEX_RADIUS, None)?;
            let motion = EMotionType::Dynamic;
            let mut settings = BodyCreationSettings::new(shape, RVec3::zero(), identity, motion, layers::MOVING);
            settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
            settings.mass_properties_override.mass = mass;
            Ok(settings)
        };

        if SCENES[self.scene] == "SpheresVsBoxes" {
            // Floor
            context.create_mesh_terrain()?;
            let bodies = context.body_interface();

            // Pressurized sphere settings
            let settings = Arc::new(default_sphere()?);
            let mut sphere = SoftBodyCreationSettings::new(settings, RVec3::zero(), identity, layers::MOVING);
            sphere.pressure = 2000.0;

            // Box settings
            let mut box_settings = dynamic_box(1.0, 100.0)?;

            for x in 0..=10 {
                for z in 0..=10 {
                    sphere.position = RVec3::new(-20.0 + 4.0 * x as Real, 5.0, -20.0 + 4.0 * z as Real);
                    bodies.create_and_add_soft_body(&sphere, EActivation::Activate)?;

                    box_settings.position = sphere.position + RVec3::new(0.0, 4.0, 0.0);
                    bodies.create_and_add_body(&box_settings, EActivation::Activate)?;
                }
            }
        } else {
            // Floor
            context.create_floor(200.0)?;
            let bodies = context.body_interface();

            // Create cloth that's fixated at the corners
            let settings = Arc::new(create_cloth_with_fixated_corners(100, 100, 0.25)?);
            let position = RVec3::new(0.0, 15.0, 0.0);
            let mut cloth = SoftBodyCreationSettings::new(settings, position, identity, layers::MOVING);
            cloth.update_position = false; // Don't update the position of the cloth as it is fixed to the world
            bodies.create_and_add_soft_body(&cloth, EActivation::Activate)?;

            // Box settings
            let mut box_settings = dynamic_box(0.5, 10.0)?;

            // Create a number of boxes that fall on the cloth
            for x in 0..=10 {
                for z in 0..=10 {
                    box_settings.position =
                        cloth.position + RVec3::new(-10.0 + 2.0 * x as Real, 2.0, -10.0 + 2.0 * z as Real);
                    bodies.create_and_add_body(&box_settings, EActivation::Activate)?;
                }
            }
        }
        Ok(())
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let scene = Value::Choice { value: &mut self.scene, names: &SCENES };
        vec![Setting { name: "Select Scene".into(), value: scene, restart: true }]
    }
}
