// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, chain_filter, group};
use crate::random::Random;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Quat, RVec3, Real, Vec3, degrees_to_radians};
use rustyjolt_physics::*;

/// Chains of boxes on sliders, and stacks of two boxes.
#[derive(Default)]
pub struct SliderConstraintTest;

impl Sample for SliderConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        const CHAIN_LENGTH: u32 = 10;

        // Create group filter
        let filter = chain_filter(CHAIN_LENGTH);
        let mut group_id = 0;

        // Create box
        const BOX_SIZE: f32 = 4.0;
        let box_shape = Shape::from(BoxShape::new(Vec3::replicate(0.5 * BOX_SIZE), DEFAULT_CONVEX_RADIUS, None)?);

        // Bodies attached through slider constraints
        for randomness in 0..2 {
            let mut position = RVec3::new(0.0, 25.0, Real::from((-randomness) as f32 * 20.0));
            let (identity, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
            let mut top = BodyCreationSettings::new(box_shape.clone(), position, identity, motion, layer);
            top.collision_group = group(&filter, group_id, 0);
            let mut prev = bodies.create_and_add_body(&top, EActivation::DontActivate)?;

            let mut random = Random::default();
            for i in 1..CHAIN_LENGTH {
                let tilted = Quat::rotation(Vec3::axis_z(), -degrees_to_radians(10.0)).rotate_axis_x();
                let (rotation, slider_axis) = if randomness == 0 {
                    position += Vec3::new(BOX_SIZE, 0.0, 0.0);
                    (Quat::identity(), tilted)
                } else {
                    let x = BOX_SIZE + random.range(-1.0, 1.0).abs();
                    let (y, z) = (random.range(-1.0, 1.0), random.range(-1.0, 1.0));
                    position += Vec3::new(x, y, z);
                    let rotation = Quat::random(|| random.bits());
                    let angle = random.range(-1.0, 1.0) * degrees_to_radians(20.0);
                    (rotation, Quat::rotation(Vec3::axis_y(), angle) * tilted)
                };
                let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                let mut segment = BodyCreationSettings::new(box_shape.clone(), position, rotation, motion, layer);
                segment.collision_group = group(&filter, group_id, i);
                let segment = bodies.create_and_add_body(&segment, EActivation::Activate)?;

                let mut settings = SliderConstraintSettings { auto_detect_point: true, ..Default::default() };
                settings.set_slider_axis(slider_axis);
                settings.limits_min = -5.0;
                settings.limits_max = 10.0;
                add_constraint(context, &settings, prev, segment);

                prev = segment;
            }

            group_id += 1;
        }

        // A dynamic box of the given half size in the current group
        let add = |size: f32, position, group_id, sub_group_id| -> Result<BodyID, Error> {
            let shape = BoxShape::new(Vec3::replicate(size), DEFAULT_CONVEX_RADIUS, None)?;
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
            settings.collision_group = group(&filter, group_id, sub_group_id);
            Ok(bodies.create_and_add_body(&settings, EActivation::Activate)?)
        };
        let slider = |axis, limits_max| {
            let mut settings = SliderConstraintSettings { auto_detect_point: true, ..Default::default() };
            settings.set_slider_axis(axis);
            settings.limits_min = 0.0;
            settings.limits_max = limits_max;
            settings
        };

        {
            // Two light bodies attached to a heavy body (gives issues if the wrong anchor point is chosen)
            let light1 = add(0.1, RVec3::new(-5.0, 7.0, Real::from(-5.2_f32)), group_id, 0)?;
            let heavy = add(5.0, RVec3::new(-5.0, 7.0, 0.0), group_id, 1)?;
            let light2 = add(0.1, RVec3::new(-5.0, 7.0, Real::from(5.2_f32)), group_id, 2)?;
            group_id += 1;

            // Note: This violates the recommendation that body 1 is heavier than body 2, therefore this constraint will
            // not work well (the rotation constraint will not be solved accurately)
            add_constraint(context, &slider(Vec3::axis_z(), 1.0), light1, heavy);

            // This constraint has the heavy body as body 1 so will work fine
            add_constraint(context, &slider(Vec3::axis_z(), 1.0), heavy, light2);
        }

        // Two bodies vertically stacked with a slider constraint, the second time using soft limits
        for (x, soft) in [(5.0, false), (10.0, true)] {
            let vert1 = add(1.0, RVec3::new(x, 9.0, 0.0), group_id, 0)?;
            let vert2 = add(1.0, RVec3::new(x, 3.0, 0.0), group_id, 1)?;
            group_id += 1;

            let mut settings = slider(Vec3::axis_y(), 2.0);
            if soft {
                settings.limits_spring_settings.frequency = 1.0;
                settings.limits_spring_settings.damping = 0.5;
            }
            add_constraint(context, &settings, vert1, vert2);
        }
        Ok(())
    }
}
