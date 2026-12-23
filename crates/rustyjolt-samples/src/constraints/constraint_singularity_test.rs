// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, group};
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use std::sync::Arc;

/// Constraints that start far from their solution.
#[derive(Default)]
pub struct ConstraintSingularityTest;

impl Sample for ConstraintSingularityTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        const BOX_SIZE: f32 = 4.0;
        let box_shape = Shape::from(BoxShape::new(Vec3::replicate(0.5 * BOX_SIZE), DEFAULT_CONVEX_RADIUS, None)?);

        const NUM_CONSTRAINT_TYPES: i32 = 2;
        const NUM_CONFIGURATIONS: i32 = 4;

        // Create group filter
        let filter = Arc::new(GroupFilterTable::new(0));

        let mut group_id = 0;
        for constraint_type in 0..NUM_CONSTRAINT_TYPES {
            for configuration in 0..NUM_CONFIGURATIONS {
                let test_position = RVec3::new(
                    Real::from(10.0 * constraint_type as f32),
                    Real::from(10.0 + 10.0 * configuration as f32),
                    0.0,
                );

                let (identity, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
                let mut body1 = BodyCreationSettings::new(box_shape.clone(), test_position, identity, motion, layer);
                body1.collision_group = group(&filter, group_id, 0);
                let body1 = bodies.create_and_add_body(&body1, EActivation::DontActivate)?;
                let position2 = test_position + Vec3::new(BOX_SIZE, 0.0, 0.0);
                let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                let mut body2 = BodyCreationSettings::new(box_shape.clone(), position2, identity, motion, layer);
                body2.collision_group = group(&filter, group_id, 0);
                let body2 = bodies.create_and_add_body(&body2, EActivation::Activate)?;

                if constraint_type == 0 {
                    let mut settings = HingeConstraintSettings::default();
                    settings.point1 = test_position + Vec3::new(0.5 * BOX_SIZE, 0.0, 0.5 * BOX_SIZE);
                    settings.point2 = settings.point1;
                    (settings.hinge_axis1, settings.hinge_axis2) = (Vec3::axis_y(), Vec3::axis_y());
                    (settings.normal_axis1, settings.normal_axis2) = (Vec3::axis_x(), Vec3::axis_x());
                    settings.limits_min = -0.01;
                    settings.limits_max = 0.01;
                    add_constraint(context, &settings, body1, body2);
                } else {
                    let settings = FixedConstraintSettings { auto_detect_point: true, ..Default::default() };
                    add_constraint(context, &settings, body1, body2);
                }

                let rotation = |axis, degrees| Quat::rotation(axis, degrees_to_radians(degrees));
                let (offset, orientation) = match configuration {
                    0 => (Vec3::new(0.0, 0.0, BOX_SIZE), rotation(Vec3::axis_y(), 180.0)),
                    1 => (
                        Vec3::new(0.0, 0.0, BOX_SIZE),
                        rotation(Vec3::axis_y(), -90.0) * rotation(Vec3::axis_x(), 180.0),
                    ),
                    2 => {
                        (Vec3::new(BOX_SIZE, 0.0, 0.0), rotation(Vec3::axis_y(), 90.0) * rotation(Vec3::axis_z(), 90.0))
                    }
                    _ => (
                        Vec3::new(-BOX_SIZE, 0.0, 0.0),
                        rotation(Vec3::axis_y(), 90.0) * rotation(Vec3::axis_z(), 90.0),
                    ),
                };

                let position = test_position + offset;
                bodies.set_position_and_rotation(body2, position, orientation, EActivation::DontActivate);

                group_id += 1;
            }
        }
        Ok(())
    }
}
