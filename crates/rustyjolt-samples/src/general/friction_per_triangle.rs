// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{Color, JPH_PI, Quat, RVec3, Vec3, std_max};
use rustyjolt_physics::*;
use std::sync::{Arc, OnceLock};

/// The friction and restitution of each material of the sample. C++: the members of `MyMaterial`.
#[derive(Default)]
struct Materials(OnceLock<Vec<(PhysicsMaterialRef, f32, f32)>>);

/// Friction per triangle.
#[derive(Default)]
pub struct FrictionPerTriangleTest(Arc<Materials>);

fn material(name: String, color: Color) -> PhysicsMaterialRef {
    Arc::new(PhysicsMaterialSimple { debug_name: name, debug_color: color })
}

impl Sample for FrictionPerTriangleTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        const NUM_SECTIONS: u32 = 5;
        const SECTION_SIZE: f32 = 50.0;

        // Create a strip of triangles
        let mut triangles = Vec::new();
        for z in 0..=NUM_SECTIONS {
            let z1 = SECTION_SIZE * (z as f32 - 0.5 * NUM_SECTIONS as f32);
            let z2 = z1 + SECTION_SIZE;

            let v1 = Vec3::new(-100.0, 0.0, z1);
            let v2 = Vec3::new(100.0, 0.0, z1);
            let v3 = Vec3::new(-100.0, 0.0, z2);
            let v4 = Vec3::new(100.0, 0.0, z2);

            triangles.push(Triangle::new(v1, v3, v4, z, 0));
            triangles.push(Triangle::new(v1, v4, v2, z, 0));
        }

        // Create materials with increasing friction
        let mut materials: Vec<_> = (0..=NUM_SECTIONS)
            .map(|i| {
                let friction = i as f32 / NUM_SECTIONS as f32;
                let color = Color::get_distinct_color(i as usize);
                (material(format!("Friction {friction}"), color), friction, 0.0)
            })
            .collect();

        // A ramp
        let mesh_materials = materials.iter().map(|m| Some(m.0.clone())).collect();
        let mesh = Arc::new(MeshShapeSettings::new(&triangles, mesh_materials));
        let rotation = Quat::rotation(Vec3::axis_x(), 0.2 * JPH_PI);
        let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
        let ramp = BodyCreationSettings::with_shape_settings(mesh, RVec3::zero(), rotation, motion, layer);
        context.body_interface().create_and_add_body(&ramp, EActivation::DontActivate)?;

        // A box with friction 1 that slides down the ramp
        let box_material = material("Box Friction 1".into(), Color::YELLOW);
        materials.push((box_material.clone(), 1.0, 0.0));
        _ = self.0.0.set(materials);
        let box_shape = BoxShape::new(Vec3::new(2.0, 2.0, 2.0), DEFAULT_CONVEX_RADIUS, Some(box_material))?;
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let position = RVec3::new(0.0, 60.0, -75.0);
        let settings = BodyCreationSettings::new(box_shape, position, rotation, motion, layer);
        context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        Ok(())
    }

    fn contact_listener(&self) -> Option<Arc<dyn ContactListener>> {
        Some(self.0.clone())
    }
}

impl Materials {
    /// Extracts friction and restitution from a body and sub shape ID.
    fn get_friction_and_restitution(&self, body: &BodyRef, id: SubShapeID) -> (f32, f32) {
        // Get the material that corresponds to the sub shape ID
        let material = body.get_shape().get_material(id);
        // A material that is not ours is the default material: use the settings of the body
        let mine = self.0.get().unwrap().iter().find(|m| Arc::ptr_eq(&m.0, &material));
        mine.map_or_else(|| (body.get_friction(), body.get_restitution()), |m| (m.1, m.2))
    }

    fn override_contact_settings(
        &self,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        // Get the custom friction and restitution for both bodies
        let (friction1, restitution1) = self.get_friction_and_restitution(&body1, manifold.sub_shape_id1);
        let (friction2, restitution2) = self.get_friction_and_restitution(&body2, manifold.sub_shape_id2);

        // Use the default formulas for combining friction and restitution
        settings.combined_friction = (friction1 * friction2).sqrt();
        settings.combined_restitution = std_max(restitution1, restitution2);
    }
}

impl ContactListener for Materials {
    fn on_contact_added(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.override_contact_settings(body1, body2, manifold, settings);
    }

    fn on_contact_persisted(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.override_contact_settings(body1, body2, manifold, settings);
    }
}
