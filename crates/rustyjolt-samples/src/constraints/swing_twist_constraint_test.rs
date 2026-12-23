// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, chain_filter, group};
use super::powered_hinge_constraint_test::slider;
use crate::{Error, PreUpdateParams, Sample, SampleContext, Setting, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3, degrees_to_radians};
use rustyjolt_physics::*;

/// A chain of capsules with swing and twist limits. The angles of the menu are in degrees.
pub struct SwingTwistConstraintTest {
    normal_half_cone_angle: f32,
    plane_half_cone_angle: f32,
    twist_min_angle: f32,
    twist_max_angle: f32,
    constraints: Vec<ConstraintId>,
}

impl Default for SwingTwistConstraintTest {
    fn default() -> Self {
        Self {
            normal_half_cone_angle: 60.0,
            plane_half_cone_angle: 20.0,
            twist_min_angle: -10.0,
            twist_max_angle: 20.0,
            constraints: Vec::new(),
        }
    }
}

impl Sample for SwingTwistConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        const HALF_CYLINDER_HEIGHT: f32 = 1.5;
        const CHAIN_LENGTH: u32 = 10;

        // Build a collision group filter that disables collision between adjacent bodies
        let filter = chain_filter(CHAIN_LENGTH);

        let mut prev = None;

        let rotation = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI);
        let mut position = RVec3::new(0.0, 25.0, 0.0);
        for i in 0..CHAIN_LENGTH {
            position += Vec3::new(2.0 * HALF_CYLINDER_HEIGHT, 0.0, 0.0);

            let (motion, layer) =
                if i == 0 { (EMotionType::Static, layers::NON_MOVING) } else { (EMotionType::Dynamic, layers::MOVING) };
            let shape = CapsuleShape::new(HALF_CYLINDER_HEIGHT, 0.5, None)?;
            let twisted = Quat::rotation(Vec3::axis_x(), 0.25 * JPH_PI * i as f32) * rotation;
            let mut segment = BodyCreationSettings::new(shape, position, twisted, motion, layer);
            segment.collision_group = group(&filter, 0, i);
            segment.allow_sleeping = i == 0;
            let segment = bodies.create_and_add_body(&segment, EActivation::Activate)?;

            if let Some(prev) = prev {
                let mut settings = SwingTwistConstraintSettings::default();
                settings.position1 = position + Vec3::new(-HALF_CYLINDER_HEIGHT, 0.0, 0.0);
                settings.position2 = settings.position1;
                (settings.twist_axis1, settings.twist_axis2) = (Vec3::axis_x(), Vec3::axis_x());
                (settings.plane_axis1, settings.plane_axis2) = (Vec3::axis_y(), Vec3::axis_y());
                settings.normal_half_cone_angle = degrees_to_radians(self.normal_half_cone_angle);
                settings.plane_half_cone_angle = degrees_to_radians(self.plane_half_cone_angle);
                settings.twist_min_angle = degrees_to_radians(self.twist_min_angle);
                settings.twist_max_angle = degrees_to_radians(self.twist_max_angle);

                self.constraints.push(add_constraint(context, &settings, prev, segment));
            }

            prev = Some(segment);
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        for &id in &self.constraints {
            context.system.with_constraint_as(id, |c: &mut SwingTwistConstraint| {
                c.set_normal_half_cone_angle(degrees_to_radians(self.normal_half_cone_angle));
                c.set_plane_half_cone_angle(degrees_to_radians(self.plane_half_cone_angle));
                c.set_twist_min_angle(degrees_to_radians(self.twist_min_angle));
                c.set_twist_max_angle(degrees_to_radians(self.twist_max_angle));
            });
        }
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        vec![
            slider("Min Twist Angle (deg)", &mut self.twist_min_angle, -180.0, 180.0, 1.0),
            slider("Max Twist Angle (deg)", &mut self.twist_max_angle, -180.0, 180.0, 1.0),
            slider("Normal Half Cone Angle (deg)", &mut self.normal_half_cone_angle, 0.0, 180.0, 1.0),
            slider("Plane Half Cone Angle (deg)", &mut self.plane_half_cone_angle, 0.0, 180.0, 1.0),
        ]
    }
}
