// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::random::{Random, shuffle};
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{Color, JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// Shows how to store per triangle user data in a mesh shape and how to retrieve it.
#[derive(Default)]
pub struct MeshShapeUserDataTest;

impl Sample for MeshShapeUserDataTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let mut random = Random::default();

        // Create regular grid of triangles
        let mut user_data = 0;
        let mut triangles = [Vec::new(), Vec::new()];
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

                for [a, b, c] in [[v1, v3, v4], [v1, v4, v2]] {
                    triangles[(random.bits() & 1) as usize].push(Triangle::new(a, b, c, 0, user_data));
                    user_data += 1;
                }
            }
        }

        // Create a compound with 2 meshes
        let mut compound_settings = StaticCompoundShapeSettings::default();
        for mut t in triangles {
            // Shuffle the triangles
            shuffle(&mut t, &mut random);

            // Create mesh
            let mut mesh_settings = MeshShapeSettings::new(&t, Vec::new());
            mesh_settings.per_triangle_user_data = true;
            compound_settings.base.add_shape(Vec3::zero(), Quat::identity(), mesh_settings.create()?, 0);
        }

        // Create body
        let rotation = Quat::rotation(Vec3::axis_x(), 0.25 * JPH_PI);
        let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
        let settings = BodyCreationSettings::new(compound_settings.create()?, RVec3::zero(), rotation, motion, layer);
        context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;

        // 1 body with zero friction
        let box_shape = BoxShape::new(Vec3::replicate(2.0), DEFAULT_CONVEX_RADIUS, None)?;
        let position = RVec3::new(0.0, 55.0, -50.0);
        let mut bcs = BodyCreationSettings::new(box_shape, position, rotation, EMotionType::Dynamic, layers::MOVING);
        bcs.friction = 0.0;
        bcs.enhanced_internal_edge_removal = true; // Needed because the 2 meshes have a lot of active edges
        context.body_interface().create_and_add_body(&bcs, EActivation::Activate)?;
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        // Cast a ray
        let ray = RRayCast { origin: params.camera.pos, direction: params.camera.forward * 100.0 };
        let query = context.system.get_narrow_phase_query();
        let Some(hit) = query.cast_ray(&ray, 1.0 + f32::EPSILON, &(), &(), &()) else { return };

        // Get body (if there was a hit)
        let Some(lock) = context.system.get_body_lock_interface().read(hit.body_id) else { return };
        if lock.body().is_in_broad_phase() {
            // Get the leaf shape (mesh shape in this case)
            let leaf = lock.body().get_shape().get_leaf_shape(hit.sub_shape_id2);
            if let Some((Shape::Mesh(shape), remainder)) = leaf {
                // Get user data from the triangle that was hit
                let user_data = shape.get_triangle_user_data(remainder);

                // Draw it on screen
                let hit_pos = ray.get_point_on_ray(hit.fraction);
                let text = format!("UserData: {user_data}");
                context.renderer.draw_text_3d(hit_pos, &text, Color::WHITE, 0.5);
            }
        }
    }
}
