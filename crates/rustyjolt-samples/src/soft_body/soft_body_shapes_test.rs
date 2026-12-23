// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_creator::{create_cloth_with_fixated_corners, default_sphere};
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3, degrees_to_radians};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;

/// Soft bodies and shapes that fall on each other.
#[derive(Default)]
pub struct SoftBodyShapesTest;

impl Sample for SoftBodyShapesTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let cube_orientation = Quat::rotation(Vec3::replicate((1.0_f32 / 3.0).sqrt()), degrees_to_radians(45.0));

        // Floor
        context.create_mesh_terrain()?;
        let bodies = context.body_interface();

        // Create cloth that's fixated at the corners
        let mut cloth = SoftBodyCreationSettings::new(
            Arc::new(create_cloth_with_fixated_corners(30, 30, 0.75)?),
            RVec3::new(0.0, 10.0, 0.0),
            Quat::rotation(Vec3::axis_y(), 0.25 * JPH_PI),
            layers::MOVING,
        );
        cloth.update_position = false; // Don't update the position of the cloth as it is fixed to the world
        cloth.make_rotation_identity = false; // Test explicitly checks if soft bodies with a rotation collide with shapes
        bodies.create_and_add_soft_body(&cloth, EActivation::Activate)?;

        // Create cube
        let mut cube = SoftBodyCreationSettings::new(
            Arc::new(SoftBodySharedSettings::create_cube(5, 0.5)?),
            RVec3::new(20.0, 10.0, 0.0),
            cube_orientation,
            layers::MOVING,
        );
        cube.restitution = 0.0;
        bodies.create_and_add_soft_body(&cube, EActivation::Activate)?;

        // Create pressurized sphere
        let position = RVec3::new(15.0, 10.0, 15.0);
        let settings = Arc::new(default_sphere()?);
        let mut sphere = SoftBodyCreationSettings::new(settings, position, Quat::identity(), layers::MOVING);
        sphere.pressure = 2000.0;
        bodies.create_and_add_soft_body(&sphere, EActivation::Activate)?;

        // Sphere below pressurized sphere
        let sphere_shape = Shape::from(SphereShape::new(1.0, None)?);
        let (position, motion) = (RVec3::new(15.5, 7.0, 15.0), EMotionType::Dynamic);
        let mut bcs =
            BodyCreationSettings::new(sphere_shape.clone(), position, Quat::identity(), motion, layers::MOVING);
        bcs.override_mass_properties = EOverrideMassProperties::CalculateInertia;
        bcs.mass_properties_override.mass = 100.0;
        bodies.create_and_add_body(&bcs, EActivation::Activate)?;

        // Various shapes above cloth
        let tetrahedron = ConvexHullShapeSettings::new(
            vec![
                Vec3::new(-2.0, -2.0, -2.0),
                Vec3::new(0.0, -2.0, 2.0),
                Vec3::new(2.0, -2.0, -2.0),
                Vec3::new(0.0, 2.0, 0.0),
            ],
            DEFAULT_CONVEX_RADIUS,
            None,
        );
        let mut compound_shape = StaticCompoundShapeSettings::default();
        let rotate_x = Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI);
        let child = Shape::from(CapsuleShape::new(2.0, 0.5, None)?);
        compound_shape.base.add_shape(Vec3::zero(), rotate_x, child, 0);
        let child = Shape::from(SphereShape::new(1.0, None)?);
        compound_shape.base.add_shape(Vec3::new(0.0, 0.0, -2.0), Quat::identity(), child, 0);
        let child = Shape::from(SphereShape::new(1.0, None)?);
        compound_shape.base.add_shape(Vec3::new(0.0, 0.0, 2.0), Quat::identity(), child, 0);
        let rotated = |shape: Shape| RotatedTranslatedShape::new(Vec3::zero(), rotate_x, shape).map(Shape::from);
        let shapes = [
            sphere_shape,
            BoxShape::new(Vec3::new(0.75, 1.0, 1.25), DEFAULT_CONVEX_RADIUS, None)?.into(),
            rotated(CapsuleShape::new(1.0, 0.5, None)?.into())?,
            rotated(TaperedCapsuleShapeSettings::new(1.0, 1.0, 0.5, None).create()?)?,
            rotated(CylinderShape::new(1.0, 0.5, DEFAULT_CONVEX_RADIUS, None)?.into())?,
            rotated(TaperedCylinderShapeSettings::new(1.0, 0.5, 1.0, DEFAULT_CONVEX_RADIUS, None).create()?)?,
            tetrahedron.create()?,
            compound_shape.create()?,
        ];
        let num_shapes = shapes.len();

        for (i, shape) in shapes.into_iter().enumerate() {
            bcs.set_shape(shape);
            bcs.position = RVec3::new(Real::from(-(num_shapes as f32) + 2.0 * i as f32), 15.0, 0.0);
            bodies.create_and_add_body(&bcs, EActivation::Activate)?;
        }
        Ok(())
    }
}
