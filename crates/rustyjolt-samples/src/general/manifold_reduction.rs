// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers, perlin_noise3};
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use std::sync::Arc;

/// Many coplanar triangles that become one contact manifold.
#[derive(Default)]
pub struct ManifoldReductionTest;

/// A compound of the same shape at several places.
fn compound(shape: &Arc<dyn ShapeSettings>, parts: &[(Vec3, Quat)]) -> Arc<dyn ShapeSettings> {
    let mut settings = StaticCompoundShapeSettings::default();
    for &(position, rotation) in parts {
        settings.base.add_shape(position, rotation, shape.clone(), 0);
    }
    Arc::new(settings)
}

impl Sample for ManifoldReductionTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        const PERTURBANCE: f32 = 0.02;

        // Create mesh of regular grid of triangles
        let height = |x: f32, z: f32| PERTURBANCE * perlin_noise3(x, 0.0, z, 256, 256, 256);
        let mut triangles = Vec::new();
        for x in -10..10 {
            for z in -10..10 {
                let x1 = 0.1 * x as f32;
                let z1 = 0.1 * z as f32;
                let x2 = x1 + 0.1;
                let z2 = z1 + 0.1;

                let v1 = Vec3::new(x1, height(x1, z1), z1);
                let v2 = Vec3::new(x2, height(x2, z1), z1);
                let v3 = Vec3::new(x1, height(x1, z2), z2);
                let v4 = Vec3::new(x2, height(x2, z2), z2);

                triangles.push(Triangle::new(v1, v3, v4, 0, 0));
                triangles.push(Triangle::new(v1, v4, v2, 0, 0));
            }
        }
        let material: PhysicsMaterialRef = Arc::new(PhysicsMaterialSimple::default());
        let mesh: Arc<dyn ShapeSettings> = Arc::new(MeshShapeSettings::new(&triangles, vec![Some(material)]));

        let add = |context: &SampleContext, shape, y: Real, z: Real, motion| {
            let dynamic = motion == EMotionType::Dynamic;
            let layer = if dynamic { layers::MOVING } else { layers::NON_MOVING };
            let position = RVec3::new(0.0, y, z);
            let mut settings =
                BodyCreationSettings::with_shape_settings(shape, position, Quat::identity(), motion, layer);
            settings.allow_sleeping = !dynamic;
            let activation = if dynamic { EActivation::Activate } else { EActivation::DontActivate };
            context.body_interface().create_and_add_body(&settings, activation)
        };

        // Floor
        let floor = Arc::new(ScaledShapeSettings::new(mesh.clone(), Vec3::replicate(20.0)));
        add(context, floor, 0.0, 0.0, EMotionType::Static)?;

        // Create a box made of meshes
        let about = Quat::rotation;
        let mesh_box = compound(
            &mesh,
            &[
                (Vec3::new(0.0, -1.0, 0.0), about(Vec3::axis_x(), JPH_PI)),
                (Vec3::new(0.0, 1.0, 0.0), Quat::identity()),
                (Vec3::new(-1.0, 0.0, 0.0), about(Vec3::axis_z(), 0.5 * JPH_PI)),
                (Vec3::new(1.0, 0.0, 0.0), about(Vec3::axis_z(), -0.5 * JPH_PI)),
                (Vec3::new(0.0, 0.0, -1.0), about(Vec3::axis_x(), -0.5 * JPH_PI)),
                (Vec3::new(0.0, 0.0, 1.0), about(Vec3::axis_x(), 0.5 * JPH_PI)),
            ],
        );

        // A convex box
        let box_shape: Arc<dyn ShapeSettings> = Arc::new(BoxShapeSettings::new(Vec3::new(1.0, 1.0, 1.0), 0.0, None));
        let row = |x: f32, y: f32| (Vec3::new(x, y, 0.0), Quat::identity());

        // Compounds of 3 mesh boxes and of 3 convex boxes. A set of 3 mesh boxes to rest on, and a set of 3 boxes that are
        // dynamic where the middle one penetrates more than the other two
        let three_mesh_boxes = compound(&mesh_box, &[row(-2.1, 0.0), row(0.0, -1.0), row(2.1, 0.0)]);
        let three_boxes = compound(&box_shape, &[row(-2.1, 0.0), row(0.0, -1.1), row(2.1, 0.0)]);
        add(context, three_mesh_boxes, 1.0, 0.0, EMotionType::Static)?;
        add(context, three_boxes, Real::from(2.95_f32), 0.0, EMotionType::Dynamic)?;

        // The same with 2, where one box is lower than the other
        let two_mesh_boxes = compound(&mesh_box, &[row(-2.1, 0.0), row(0.0, -1.0)]);
        let two_boxes = compound(&box_shape, &[row(-2.1, 0.0), row(0.0, -1.0)]);
        add(context, two_mesh_boxes, 1.0, 4.0, EMotionType::Static)?;
        add(context, two_boxes, 4.0, 4.0, EMotionType::Dynamic)?;

        // A box on 2 meshes under a small angle: with 2 degrees the manifolds are merged, with 3 degrees they are not
        for (angle, z) in [(2.0, -4.0), (3.0, -8.0)] {
            let two_meshes = compound(
                &mesh,
                &[
                    (Vec3::new(1.0, 0.0, 0.0), about(Vec3::axis_z(), degrees_to_radians(angle))),
                    (Vec3::new(-1.0, 0.0, 0.0), about(Vec3::axis_z(), degrees_to_radians(-angle))),
                ],
            );
            add(context, two_meshes, 1.0, z, EMotionType::Static)?;
            add(context, box_shape.clone(), 4.0, z, EMotionType::Dynamic)?;
        }
        Ok(())
    }
}
