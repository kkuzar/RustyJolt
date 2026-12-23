// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use std::sync::Arc;

/// Bodies that slide over internal edges, with and without the enhanced removal.
#[derive(Default)]
pub struct EnhancedInternalEdgeRemovalTest {
    level_ball: BodyID,
}

fn moving(shape: impl Into<Shape>, position: RVec3) -> BodyCreationSettings {
    BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, layers::MOVING)
}

fn moving_settings(shape: StaticCompoundShapeSettings, position: RVec3) -> BodyCreationSettings {
    let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
    BodyCreationSettings::with_shape_settings(Arc::new(shape), position, Quat::identity(), motion, layer)
}

fn fixed(shape: Arc<dyn ShapeSettings>, position: RVec3, rotation: Quat) -> BodyCreationSettings {
    BodyCreationSettings::with_shape_settings(shape, position, rotation, EMotionType::Static, layers::NON_MOVING)
}

fn add(context: &SampleContext, settings: &BodyCreationSettings) -> Result<BodyID, Error> {
    let dynamic = settings.motion_type == EMotionType::Dynamic;
    let activation = if dynamic { EActivation::Activate } else { EActivation::DontActivate };
    Ok(context.body_interface().create_and_add_body(settings, activation)?)
}

fn box_shape(half_extent: Vec3) -> Result<Shape, Error> {
    Ok(BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None)?.into())
}

/// Two triangles for each square of a grid.
fn grid(size: f32, x_count: i32, z_count: i32) -> Vec<Triangle> {
    let mut triangles = Vec::new();
    for x in -x_count..x_count {
        for z in -z_count..z_count {
            let x1 = size * x as f32;
            let z1 = size * z as f32;
            let x2 = x1 + size;
            let z2 = z1 + size;

            let v1 = Vec3::new(x1, 0.0, z1);
            let v2 = Vec3::new(x2, 0.0, z1);
            let v3 = Vec3::new(x1, 0.0, z2);
            let v4 = Vec3::new(x2, 0.0, z2);

            triangles.push(Triangle::new(v1, v3, v4, 0, 0));
            triangles.push(Triangle::new(v1, v4, v2, 0, 0));
        }
    }
    triangles
}

fn mesh(triangles: &[[[f32; 3]; 3]]) -> MeshShapeSettings {
    let triangle = |&[v1, v2, v3]: &[[f32; 3]; 3]| {
        let vertex = |[x, y, z]: [f32; 3]| Vec3::new(x, y, z);
        Triangle::new(vertex(v1), vertex(v2), vertex(v3), 0, 0)
    };
    MeshShapeSettings::new(&triangles.iter().map(triangle).collect::<Vec<_>>(), Vec::new())
}

fn create_sliding_objects(context: &mut SampleContext, start: RVec3) -> Result<(), Error> {
    let mut pos = start - RVec3::new(0.0, 0.0, 12.0);
    for (enhanced_removal, label) in [(false, "Normal"), (true, "Enhanced edge removal")] {
        let mut slide = |shape: BodyCreationSettings, step: Real| -> Result<(), Error> {
            let mut settings = shape;
            settings.position = pos;
            settings.linear_velocity = Vec3::new(20.0, 0.0, 0.0);
            settings.enhanced_internal_edge_removal = enhanced_removal;
            let id = add(context, &settings)?;
            context.set_body_label(id, label);
            pos += RVec3::new(0.0, 0.0, step);
            Ok(())
        };

        slide(moving(box_shape(Vec3::replicate(2.0))?, RVec3::zero()), 5.0)?;
        slide(moving(SphereShape::new(2.0, None)?, RVec3::zero()), 5.0)?;

        let part = box_shape(Vec3::replicate(0.2))?;
        let mut compound = StaticCompoundShapeSettings::default();
        let side = |i: i32| if i == 0 { -1.8 } else { 1.8 };
        for x in 0..2 {
            for y in 0..2 {
                for z in 0..2 {
                    let offset = Vec3::new(side(x), side(y), side(z));
                    compound.base.add_shape(offset, Quat::identity(), part.clone(), 0);
                }
            }
        }
        slide(moving_settings(compound, RVec3::zero()), 7.0)?;
    }
    Ok(())
}

impl Sample for EnhancedInternalEdgeRemovalTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let identity = Quat::identity();

        {
            let mut compound_settings = StaticCompoundShapeSettings::default();
            const SIZE: f32 = 2.0;
            let part = box_shape(Vec3::replicate(0.5 * SIZE))?;
            for x in -10..10 {
                for z in -10..10 {
                    let offset = Vec3::new(SIZE * x as f32, 0.0, SIZE * z as f32);
                    compound_settings.base.add_shape(offset, identity, part.clone(), 0);
                }
            }
            let position = RVec3::new(0.0, -1.0, -40.0);
            let id = add(context, &fixed(Arc::new(compound_settings), position, identity))?;
            context.set_body_label(id, "Dense grid of boxes");

            create_sliding_objects(context, RVec3::new(-18.0, 1.9, -40.0))?;
        }

        {
            let mut mesh_settings = MeshShapeSettings::new(&grid(2.0, 10, 10), Vec::new());
            // Turn off regular active edge determination so that we only rely on the enhanced removal flag
            mesh_settings.active_edge_cos_threshold_angle = -1.0;
            let id = add(context, &fixed(Arc::new(mesh_settings), RVec3::zero(), identity))?;
            context.set_body_label(id, "Dense triangle mesh");

            create_sliding_objects(context, RVec3::new(-18.0, 1.9, 0.0))?;
        }

        {
            const HEIGHT: f32 = 0.5;
            const HALF_WIDTH: f32 = 5.0;
            const HALF_LENGTH: f32 = 2.0;
            let (l, w, h) = (HALF_LENGTH, HALF_WIDTH, HEIGHT);
            let ramp = mesh(&[
                [[-l, 0.0, w], [l, 0.0, -w], [-l, 0.0, -w]],
                [[-l, 0.0, w], [l, 0.0, w], [l, 0.0, -w]],
                [[l, h, w], [l, h, -w], [l, 0.0, w]],
                [[l, 0.0, w], [l, h, -w], [l, 0.0, -w]],
            ]);
            add(context, &fixed(Arc::new(ramp), RVec3::new(0.0, 0.0, 30.0), identity))?;

            let mut z = 28.0;
            for enhanced_removal in [false, true] {
                let mut sphere = moving(SphereShape::new(1.0, None)?, RVec3::new(0.0, 1.0, z));
                sphere.linear_velocity = Vec3::new(20.0, 0.0, 0.0);
                sphere.enhanced_internal_edge_removal = enhanced_removal;
                add(context, &sphere)?;
                z += 4.0;
            }
        }

        {
            let plane_mesh: Arc<dyn ShapeSettings> = Arc::new(mesh(&[
                [[-10.0, 0.0, -10.0], [-10.0, 0.0, 10.0], [10.0, 0.0, 10.0]],
                [[-10.0, 0.0, -10.0], [10.0, 0.0, 10.0], [10.0, 0.0, -10.0]],
            ]));
            let ball = |position| -> Result<BodyCreationSettings, Error> {
                let mut ball = moving(SphereShape::new(0.5, None)?, position);
                ball.enhanced_internal_edge_removal = true;
                ball.friction = 1.0;
                ball.override_mass_properties = EOverrideMassProperties::CalculateInertia;
                ball.mass_properties_override.mass = 1.0;
                Ok(ball)
            };

            let mut level_plane = fixed(plane_mesh.clone(), RVec3::new(-10.0, 0.0, 50.0), identity);
            level_plane.friction = 1.0;
            let id = add(context, &level_plane)?;
            context.set_body_label(id, "Dense triangle mesh");

            self.level_ball = add(context, &ball(RVec3::new(-10.0, 1.0, 41.0))?)?;

            let tilt = Quat::rotation(Vec3::axis_x(), degrees_to_radians(45.0));
            let mut slope_plane = fixed(plane_mesh, RVec3::new(10.0, 0.0, 50.0), tilt);
            slope_plane.friction = 1.0;
            let id = add(context, &slope_plane)?;
            context.set_body_label(id, "Dense triangle mesh");

            add(context, &ball(RVec3::new(10.0, 8.0, 44.0))?)?;
        }

        {
            let shape = box_shape(Vec3::replicate(2.5))?;
            let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
            let box_bcs = BodyCreationSettings::new(shape, RVec3::new(0.0, 0.0, 70.0), identity, motion, layer);
            add(context, &box_bcs)?;

            let mut compound = StaticCompoundShapeSettings::default();
            let part = box_shape(Vec3::new(2.5, 0.1, 0.1))?;
            compound.base.add_shape(Vec3::new(-2.5, 0.0, 0.0), identity, part, 0);
            let part = box_shape(Vec3::new(0.1, 1.0, 1.0))?;
            compound.base.add_shape(Vec3::new(0.1, 0.0, 0.0), identity, part, 0);
            let mut compound_bcs = moving_settings(compound, RVec3::new(2.0, 5.0, 70.0));
            compound_bcs.enhanced_internal_edge_removal = true;
            add(context, &compound_bcs)?;
        }

        {
            let mut mesh_settings = MeshShapeSettings::new(&grid(0.25, 100, 5), Vec::new());
            // Turn off regular active edge determination so that we only rely on the enhanced removal flag
            mesh_settings.active_edge_cos_threshold_angle = -1.0;
            let id = add(context, &fixed(Arc::new(mesh_settings), RVec3::new(0.0, 0.0, 80.0), identity))?;
            context.set_body_label(id, "Dense triangle mesh");

            let position = RVec3::new(-24.0, 0.9, 80.0);
            let mut box_bcs = moving(box_shape(Vec3::replicate(1.0))?, position);
            box_bcs.linear_velocity = Vec3::new(20.0, 0.0, 0.0);
            box_bcs.enhanced_internal_edge_removal = true;
            add(context, &box_bcs)?;
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let torque = Vec3::new(JPH_PI * 4.0, 0.0, 0.0);
        context.body_interface().add_torque(self.level_ball, torque, EActivation::Activate);
    }
}
