// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Mat44, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Scaled convex hulls.
#[derive(Default)]
pub struct ScaledConvexHullShapeTest;

impl Sample for ScaledConvexHullShapeTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let add = |shape: Shape, position| {
            let (rotation, motion, layer) = (Quat::identity(), EMotionType::Dynamic, layers::MOVING);
            let settings = BodyCreationSettings::new(shape, position, rotation, motion, layer);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)
        };

        // Create tetrahedron
        let tetrahedron =
            vec![Vec3::zero(), Vec3::new(10.0, 0.0, 12.5), Vec3::new(15.0, 0.0, 2.5), Vec3::new(10.0, -5.0, 5.0)];

        // Create box
        let mut box_ = vec![
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(-1.0, 2.0, 3.0),
            Vec3::new(1.0, -2.0, 3.0),
            Vec3::new(-1.0, -2.0, 3.0),
            Vec3::new(1.0, 2.0, -3.0),
            Vec3::new(-1.0, 2.0, -3.0),
            Vec3::new(1.0, -2.0, -3.0),
            Vec3::new(-1.0, -2.0, -3.0),
        ];
        let m = Mat44::translation(Vec3::new(3.0, -2.0, 1.0))
            * Mat44::rotation_y(0.2 * JPH_PI)
            * Mat44::rotation_z(0.1 * JPH_PI);
        for v in &mut box_ {
            *v = m * *v;
        }

        for (i, points) in [tetrahedron, box_].into_iter().enumerate() {
            let shape = ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None).create()?;
            let z = Real::from(i as f32 * 20.0);
            add(shape.clone(), RVec3::new(-40.0, 10.0, z))?;
            for (scale, x) in [
                (Vec3::replicate(0.25), -20.0),
                (Vec3::new(0.25, 0.5, 1.5), 0.0),
                (Vec3::new(-0.25, 0.5, -1.5), 20.0),
                (Vec3::new(-0.25, 0.5, 1.5), 40.0),
            ] {
                add(ScaledShape::new(shape.clone(), scale)?.into(), RVec3::new(x, 10.0, z))?;
            }
        }
        Ok(())
    }
}
