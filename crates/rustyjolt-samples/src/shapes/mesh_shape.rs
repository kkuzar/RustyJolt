// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{Color, JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// A mesh with materials, and a box that slides over it.
#[derive(Default)]
pub struct MeshShapeTest;

impl Sample for MeshShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Create regular grid of triangles
        let mut max_material_index = 0;
        let mut triangles = Vec::new();
        for x in -10..10 {
            for z in -10..10 {
                let x1 = 10.0 * x as f32;
                let z1 = 10.0 * z as f32;
                let x2 = x1 + 10.0;
                let z2 = z1 + 10.0;

                let v1 = Vec3::new(x1, 0.0, z1);
                let v2 = Vec3::new(x2, 0.0, z1);
                let v3 = Vec3::new(x1, 0.0, z2);
                let v4 = Vec3::new(x2, 0.0, z2);

                let material_index = ((v1 + v2 + v3 + v4).length() / 40.0) as u32;
                max_material_index = max_material_index.max(material_index);
                triangles.push(Triangle::new(v1, v3, v4, material_index, 0));
                triangles.push(Triangle::new(v1, v4, v2, material_index, 0));
            }
        }

        // Create materials
        let material = |debug_name, debug_color| -> PhysicsMaterialRef {
            Arc::new(PhysicsMaterialSimple { debug_name, debug_color })
        };
        let materials = (0..=max_material_index)
            .map(|i| Some(material(format!("Material {i}"), Color::get_distinct_color(i as usize))));

        // Floor
        let mesh = MeshShapeSettings::new(&triangles, materials.collect()).create()?;
        let rotation = Quat::rotation(Vec3::axis_x(), 0.25 * JPH_PI);
        let settings =
            BodyCreationSettings::new(mesh, RVec3::zero(), rotation, EMotionType::Static, layers::NON_MOVING);
        context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;

        // 1 body with zero friction to test active edge detection
        let box_material = material("Box Material".into(), Color::YELLOW);
        let box_shape = BoxShape::new(Vec3::new(2.0, 2.0, 2.0), DEFAULT_CONVEX_RADIUS, Some(box_material))?;
        let position = RVec3::new(0.0, 55.0, -50.0);
        let settings = BodyCreationSettings::new(box_shape, position, rotation, EMotionType::Dynamic, layers::MOVING);
        let bodies = context.body_interface();
        let body = bodies.create_body(&settings)?;
        bodies.set_friction(body, 0.0);
        bodies.add_body(body, EActivation::Activate)?;
        Ok(())
    }
}
