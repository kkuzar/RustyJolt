// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::add_constraint;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{Color, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Two chains that solve their constraints in opposite order.
#[derive(Default)]
pub struct ConstraintPriorityTest {
    constraints: Vec<ConstraintId>,
}

impl Sample for ConstraintPriorityTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let bodies = context.body_interface();
        const BOX_SIZE: f32 = 1.0;
        let box_shape = Shape::from(BoxShape::new(Vec3::new(0.5 * BOX_SIZE, 0.2, 0.2), DEFAULT_CONVEX_RADIUS, None)?);

        const NUM_BODIES: u32 = 20;

        // Bodies attached through fixed constraints
        for priority in 0..2 {
            let mut position = RVec3::new(0.0, 10.0, Real::from(0.2 * priority as f32));
            let (identity, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
            let top = BodyCreationSettings::new(box_shape.clone(), position, identity, motion, layer);
            let mut prev = bodies.create_and_add_body(&top, EActivation::DontActivate)?;

            for i in 1..NUM_BODIES {
                position += Vec3::new(BOX_SIZE, 0.0, 0.0);

                // Putting all bodies in the NON_MOVING layer so they won't collide
                let motion = EMotionType::Dynamic;
                let segment = BodyCreationSettings::new(box_shape.clone(), position, identity, motion, layer);
                let segment = bodies.create_and_add_body(&segment, EActivation::Activate)?;

                let mut settings = FixedConstraintSettings { auto_detect_point: true, ..Default::default() };
                // Priority is reversed for one chain compared to the other
                settings.base.base.constraint_priority = if priority == 0 { i } else { NUM_BODIES - i };
                self.constraints.push(add_constraint(context, &settings, prev, segment));

                prev = segment;
            }
        }
        Ok(())
    }

    fn post_physics_update(&mut self, context: &mut SampleContext, _delta_time: f32) {
        for &id in &self.constraints {
            let constraint = context.system.with_constraint_as(id, |c: &mut FixedConstraint| {
                (c.get_body1(), c.get_body2(), c.base().constraint_priority)
            });
            let (body1, body2, priority) = constraint.expect("lives as long as the world");
            let bodies = context.body_interface();
            let center = 0.5 * (bodies.get_center_of_mass_position(body1) + bodies.get_center_of_mass_position(body2));
            context.renderer.draw_text_3d(center, &format!("Priority: {priority}"), Color::WHITE, 0.2);
        }
    }
}
