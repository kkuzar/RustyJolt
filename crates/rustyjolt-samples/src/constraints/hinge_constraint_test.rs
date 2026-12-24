// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, chain_filter, group};
use crate::random::Random;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3, degrees_to_radians};
use rustyjolt_physics::*;

/// Chains of boxes and two doors on a hinge.
#[derive(Default)]
pub struct HingeConstraintTest;

impl Sample for HingeConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        const BOX_SIZE: f32 = 4.0;
        let box_shape = Shape::from(BoxShape::new(Vec3::replicate(0.5 * BOX_SIZE), DEFAULT_CONVEX_RADIUS, None)?);
        const CHAIN_LENGTH: u32 = 15;
        const MIN_ANGLE: f32 = degrees_to_radians(-10.0);
        const MAX_ANGLE: f32 = degrees_to_radians(20.0);

        let filter = chain_filter(CHAIN_LENGTH);
        let fixed = |shape: Shape, position| {
            let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
            BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer)
        };
        let dynamic = |shape: Shape, position, rotation| {
            BodyCreationSettings::new(shape, position, rotation, EMotionType::Dynamic, layers::MOVING)
        };

        // Bodies attached through hinge constraints
        for randomness in 0..2 {
            let group_id = randomness as u32;

            let mut position = RVec3::new(0.0, 50.0, Real::from((-randomness) as f32 * 20.0));
            let mut top = fixed(box_shape.clone(), position);
            top.collision_group = group(&filter, group_id, 0);
            let mut prev = bodies.create_and_add_body(&top, EActivation::DontActivate)?;

            let mut random = Random::default();
            for i in 1..CHAIN_LENGTH {
                let rotation = if randomness == 0 {
                    position += Vec3::new(BOX_SIZE, 0.0, 0.0);
                    Quat::identity()
                } else {
                    let x = BOX_SIZE + random.range(-1.0, 1.0).abs();
                    let (y, z) = (random.range(-1.0, 1.0), random.range(-1.0, 1.0));
                    position += Vec3::new(x, y, z);
                    Quat::random(|| random.bits())
                };
                let mut segment = dynamic(box_shape.clone(), position, rotation);
                segment.collision_group = group(&filter, group_id, i);
                let segment = bodies.create_and_add_body(&segment, EActivation::Activate)?;

                let mut settings = HingeConstraintSettings::default();
                let (offset, axis) = if (i & 1) == 0 {
                    (Vec3::new(-0.5 * BOX_SIZE, 0.0, 0.5 * BOX_SIZE), Vec3::axis_y())
                } else {
                    (Vec3::new(-0.5 * BOX_SIZE, -0.5 * BOX_SIZE, 0.0), Vec3::axis_z())
                };
                (settings.point1, settings.point2) = (position + offset, position + offset);
                (settings.hinge_axis1, settings.hinge_axis2) = (axis, axis);
                (settings.normal_axis1, settings.normal_axis2) = (Vec3::axis_x(), Vec3::axis_x());
                settings.limits_min = MIN_ANGLE;
                settings.limits_max = MAX_ANGLE;
                add_constraint(context, &settings, prev, segment);

                prev = segment;
            }
        }

        // Two bodies connected with a hard hinge, and two with a soft one
        for (x, soft) in [(4.0, false), (10.0, true)] {
            let small_box = || Ok::<_, Error>(Shape::from(BoxShape::new(Vec3::one(), DEFAULT_CONVEX_RADIUS, None)?));
            let mut body1 = fixed(small_box()?, RVec3::new(x, 5.0, 0.0));
            body1.collision_group = group(&filter, 0, 0);
            let body1 = bodies.create_and_add_body(&body1, EActivation::DontActivate)?;
            let mut body2 = dynamic(small_box()?, RVec3::new(x + 2.0, 5.0, 0.0), Quat::identity());
            body2.collision_group = group(&filter, 0, 1);
            let body2 = bodies.create_and_add_body(&body2, EActivation::Activate)?;

            let mut hinge = HingeConstraintSettings::default();
            (hinge.point1, hinge.point2) = (RVec3::new(x + 1.0, 4.0, 0.0), RVec3::new(x + 1.0, 4.0, 0.0));
            (hinge.hinge_axis1, hinge.hinge_axis2) = (Vec3::axis_z(), Vec3::axis_z());
            (hinge.normal_axis1, hinge.normal_axis2) = (Vec3::axis_y(), Vec3::axis_y());
            hinge.limits_min = degrees_to_radians(-10.0);
            hinge.limits_max = degrees_to_radians(110.0);
            if soft {
                hinge.limits_spring_settings.frequency = 1.0;
                hinge.limits_spring_settings.damping = 0.5;
            }
            add_constraint(context, &hinge, body1, body2);
        }
        Ok(())
    }
}
