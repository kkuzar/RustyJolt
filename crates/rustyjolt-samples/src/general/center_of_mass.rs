// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// Shapes with the center of mass outside of their center.
#[derive(Default)]
pub struct CenterOfMassTest;

impl Sample for CenterOfMassTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let add = |context: &SampleContext, shape, z: Real, rotation| {
            let position = RVec3::new(0.0, 10.0, z);
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let settings = BodyCreationSettings::with_shape_settings(shape, position, rotation, motion, layer);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)
        };

        // Compound shape with center of mass offset
        let mut compound1 = StaticCompoundShapeSettings::default();
        let sphere = Shape::from(SphereShape::new(2.0, None)?);
        compound1.base.add_shape(Vec3::new(10.0, 0.0, 0.0), Quat::identity(), sphere, 0);
        add(context, Arc::new(compound1), 0.0, Quat::identity())?;

        // Create box with center of mass offset
        let corners = [
            [10.0, 10.0, 10.0],
            [5.0, 10.0, 10.0],
            [10.0, 5.0, 10.0],
            [5.0, 5.0, 10.0],
            [10.0, 10.0, 5.0],
            [5.0, 10.0, 5.0],
            [10.0, 5.0, 5.0],
            [5.0, 5.0, 5.0],
        ];
        let points = corners.map(|[x, y, z]| Vec3::new(x, y, z)).to_vec();
        let hull = Arc::new(ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None));
        add(context, hull, 20.0, Quat::rotation(Vec3::axis_x(), 0.25 * JPH_PI))?;

        // Compound
        let mut compound2 = StaticCompoundShapeSettings::default();
        let rotation = Quat::rotation(Vec3::axis_x(), 0.25 * JPH_PI);
        let capsule = Shape::from(CapsuleShape::new(5.0, 1.0, None)?);
        compound2.base.add_shape(Vec3::new(10.0, 0.0, 0.0), rotation, capsule, 0);
        for (y, radius) in [(-5.0, 4.0), (5.0, 2.0)] {
            let sphere = Shape::from(SphereShape::new(radius, None)?);
            compound2.base.add_shape(rotation * Vec3::new(10.0, y, 0.0), Quat::identity(), sphere, 0);
        }
        add(context, Arc::new(compound2), 40.0, Quat::identity())?;
        Ok(())
    }
}
