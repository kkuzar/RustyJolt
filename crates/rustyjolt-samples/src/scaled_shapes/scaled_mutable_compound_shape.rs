// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::*;

/// Scaled mutable compounds.
#[derive(Default)]
pub struct ScaledMutableCompoundShapeTest;

impl Sample for ScaledMutableCompoundShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let add = |shape: Shape, position| {
            let (rotation, motion, layer) = (Quat::identity(), EMotionType::Dynamic, layers::MOVING);
            let settings = BodyCreationSettings::new(shape, position, rotation, motion, layer);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)
        };

        let hull = |points: [Vec3; 8]| ConvexHullShapeSettings::new(points.to_vec(), DEFAULT_CONVEX_RADIUS, None);
        let end1_shape = hull([
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 1.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 1.0),
            Vec3::new(2.0, 1.0, 0.0),
            Vec3::new(2.0, 1.0, 1.0),
        ]);
        let end2_shape = hull([
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 5.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 5.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 5.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(1.0, 1.0, 5.0),
        ]);
        let center_shape = hull([
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 1.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 1.0),
            Vec3::new(10.0, 1.0, 0.0),
            Vec3::new(10.0, 1.0, 1.0),
        ]);

        let mut compound_shape = MutableCompoundShapeSettings::default();
        let rotation = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI);
        compound_shape.base.add_shape(Vec3::new(-5.0, -1.5, -0.5), rotation, end1_shape, 0);
        compound_shape.base.add_shape(Vec3::new(5.0, -0.5, -0.5), Quat::identity(), end2_shape, 0);
        compound_shape.base.add_shape(Vec3::new(-5.0, -0.5, -0.5), Quat::identity(), center_shape, 0);
        let shape = compound_shape.create()?;

        add(shape.clone(), RVec3::new(-40.0, 10.0, 0.0))?;

        for (scale, x) in [
            (Vec3::replicate(0.25), -20.0),
            (Vec3::new(0.25, 0.5, 1.5), 0.0),
            (Vec3::new(-0.25, 0.5, -1.5), 20.0),
            (Vec3::new(-0.25, 0.5, 1.5), 40.0),
        ] {
            add(ScaledShape::new(shape.clone(), scale)?.into(), RVec3::new(x, 10.0, 0.0))?;
        }
        Ok(())
    }
}
