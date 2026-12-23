// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, chain_filter, group};
use crate::random::Random;
use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

/// Chains of boxes, two light boxes on a heavy one and a tower, all with fixed constraints.
#[derive(Default)]
pub struct FixedConstraintTest;

impl Sample for FixedConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        const BOX_SIZE: f32 = 4.0;
        let box_shape = Shape::from(BoxShape::new(Vec3::replicate(0.5 * BOX_SIZE), DEFAULT_CONVEX_RADIUS, None)?);

        const NUM_BODIES: u32 = 10;

        // Build a collision group filter that disables collision between adjacent bodies
        let filter = chain_filter(NUM_BODIES);
        let dynamic = |shape: Shape, position, rotation| {
            BodyCreationSettings::new(shape, position, rotation, EMotionType::Dynamic, layers::MOVING)
        };
        let auto_detect = || FixedConstraintSettings { auto_detect_point: true, ..Default::default() };

        // Bodies attached through fixed constraints
        for randomness in 0..2 {
            let group_id = randomness as u32;

            let mut position = RVec3::new(0.0, 25.0, Real::from((-randomness) as f32 * 20.0));
            let (identity, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
            let mut top = BodyCreationSettings::new(box_shape.clone(), position, identity, motion, layer);
            top.collision_group = group(&filter, group_id, 0);
            let mut prev = bodies.create_and_add_body(&top, EActivation::DontActivate)?;

            let mut random = Random::default();
            for i in 1..NUM_BODIES {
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

                add_constraint(context, &auto_detect(), prev, segment);

                prev = segment;
            }
        }

        {
            // Two light bodies attached to a heavy body (gives issues if the wrong anchor point is chosen)
            let add = |size: f32, z: f32| -> Result<BodyID, Error> {
                let shape = BoxShape::new(Vec3::replicate(size), DEFAULT_CONVEX_RADIUS, None)?;
                let position = RVec3::new(-5.0, 7.0, Real::from(z));
                let settings = dynamic(shape.into(), position, Quat::identity());
                Ok(bodies.create_and_add_body(&settings, EActivation::Activate)?)
            };
            let light1 = add(0.1, -5.2)?;
            let heavy = add(5.0, 0.0)?;
            let light2 = add(0.1, 5.2)?;

            add_constraint(context, &auto_detect(), light1, heavy);

            add_constraint(context, &auto_detect(), heavy, light2);
        }

        {
            // A tower of beams and crossbeams (note that it is not recommended to make constructs with this many fixed
            // constraints, this is not always stable)
            let base_position = RVec3::new(0.0, 25.0, -40.0);
            let base_rotation = Quat::rotation(Vec3::axis_z(), -0.5 * JPH_PI);

            let pillar = Shape::from(BoxShape::new(Vec3::new(0.1, 1.0, 0.1), 0.0, None)?);
            let beam = Shape::from(BoxShape::new(Vec3::new(0.01, 1.5, 0.1), 0.0, None)?);

            let mut prev_pillars = [BodyID::INVALID; 4]; // The world

            // For convenience, we disable collisions between all objects in the tower
            let add = |shape: Shape, position: Vec3, rotation| -> Result<BodyID, Error> {
                let mut settings = dynamic(shape, base_position + base_rotation * position, rotation);
                settings.collision_group = group(&filter, 0, 0);
                Ok(bodies.create_and_add_body(&settings, EActivation::Activate)?)
            };
            let attach = |body1, body2, more_steps: bool| {
                let mut constraint = auto_detect();
                if more_steps {
                    // This structure needs more solver steps to be stable
                    constraint.base.base.num_velocity_steps_override = 64;
                    constraint.base.base.num_position_steps_override = 64;
                }
                add_constraint(context, &constraint, body1, body2);
            };

            let mut center = Vec3::zero();
            for _y in 0..10 {
                // Create pillars
                let mut pillars = [BodyID::INVALID; 4];
                for (i, body) in pillars.iter_mut().enumerate() {
                    let rotation = Quat::rotation(Vec3::axis_y(), i as f32 * 0.5 * JPH_PI);
                    *body = add(pillar.clone(), center + rotation * Vec3::new(1.0, 1.0, 1.0), base_rotation)?;
                }

                for i in 0..4 {
                    let rotation = Quat::rotation(Vec3::axis_y(), i as f32 * 0.5 * JPH_PI);

                    // Create cross beam
                    let tilt = base_rotation * rotation * Quat::rotation(Vec3::axis_x(), 0.3 * JPH_PI);
                    let cross = add(beam.clone(), center + rotation * Vec3::new(1.105, 1.0, 0.0), tilt)?;

                    // Attach cross beam to pillars
                    for j in 0..2 {
                        attach(pillars[(i + j) % 4], cross, true);
                    }

                    // Attach to previous pillar
                    attach(prev_pillars[i], pillars[i], true);

                    prev_pillars[i] = pillars[i];
                }

                center += Vec3::new(0.0, 2.0, 0.0);
            }

            // Create top
            let shape = BoxShape::new(Vec3::new(1.2, 0.1, 1.2), DEFAULT_CONVEX_RADIUS, None)?;
            let top = add(shape.into(), center + Vec3::new(0.0, 0.1, 0.0), base_rotation)?;

            // Attach top to pillars
            for pillar in prev_pillars {
                attach(pillar, top, false);
            }
        }
        Ok(())
    }
}
