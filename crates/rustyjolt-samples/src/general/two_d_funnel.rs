// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// A simulation in two dimensions.
#[derive(Default)]
pub struct TwoDFunnelTest;

impl Sample for TwoDFunnelTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        let wall = Shape::from(BoxShape::new(Vec3::new(0.1, 10.0, 1.0), DEFAULT_CONVEX_RADIUS, None)?);

        // 2D funnel
        for (x, angle) in [(-12.0, 0.2), (12.0, -0.2)] {
            let rotation = Quat::rotation(Vec3::axis_z(), angle * JPH_PI);
            let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
            let settings = BodyCreationSettings::new(wall.clone(), RVec3::new(x, 8.0, -5.0), rotation, motion, layer);
            context.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?;
        }

        // Shapes falling in 2D funnel
        let shapes = [
            Shape::from(SphereShape::new(0.5, None)?),
            Shape::from(BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?),
            Shape::from(CapsuleShape::new(0.2, 0.3, None)?),
        ];
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let mut settings = BodyCreationSettings::new(shapes[0].clone(), RVec3::zero(), Quat::identity(), motion, layer);
        settings.allowed_dofs = EAllowedDOFs::PLANE_2D;
        for x in 0..20_usize {
            for y in 0..10_usize {
                settings.set_shape(shapes[(x * y) % shapes.len()].clone());
                settings.position = RVec3::new(-10.0 + x as Real, 10.0 + y as Real, -5.0);
                context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
            }
        }
        Ok(())
    }
}
