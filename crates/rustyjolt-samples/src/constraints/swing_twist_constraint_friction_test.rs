// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, group};
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::sync::Arc;

/// A capsule on a swing twist joint whose motors are on and off in turns.
#[derive(Default)]
pub struct SwingTwistConstraintFrictionTest {
    time: f32,
    constraint: Option<ConstraintId>,
}

impl Sample for SwingTwistConstraintFrictionTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        // Create group filter
        let filter = Arc::new(GroupFilterTable::new(0));

        const HALF_CYLINDER_HEIGHT: f32 = 1.5;
        let capsule = Shape::from(CapsuleShape::new(HALF_CYLINDER_HEIGHT, 0.5, None)?);

        let body1_position = RVec3::new(0.0, 10.0, 0.0);
        let (identity, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        let mut body1 = BodyCreationSettings::new(capsule.clone(), body1_position, identity, motion, layer);
        body1.collision_group = group(&filter, 0, 0);
        let body1 = bodies.create_and_add_body(&body1, EActivation::DontActivate)?;

        let body2_position = body1_position + Vec3::new(0.0, -2.0 * HALF_CYLINDER_HEIGHT, 0.0);
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let mut body2 = BodyCreationSettings::new(capsule, body2_position, identity, motion, layer);
        body2.collision_group = group(&filter, 0, 0);
        body2.linear_damping = 0.0;
        body2.angular_damping = 0.0;
        body2.allow_sleeping = false;
        let body2 = bodies.create_and_add_body(&body2, EActivation::Activate)?;

        let mut settings = SwingTwistConstraintSettings::default();
        settings.position1 = body1_position + Vec3::new(0.0, -HALF_CYLINDER_HEIGHT, 0.0);
        settings.position2 = settings.position1;
        (settings.twist_axis1, settings.twist_axis2) = (Vec3::new(0.0, -1.0, 0.0), Vec3::new(0.0, -1.0, 0.0));
        (settings.plane_axis1, settings.plane_axis2) = (Vec3::axis_x(), Vec3::axis_x());
        settings.normal_half_cone_angle = degrees_to_radians(90.0);
        settings.plane_half_cone_angle = degrees_to_radians(90.0);
        settings.twist_min_angle = -JPH_PI;
        settings.twist_max_angle = JPH_PI;
        let body2_inertia = {
            let lock = context.system.get_body_lock_interface().read(body2).expect("added above");
            (lock.body().get_local_space_inverse_inertia().inversed_3x3() * Vec3::axis_y()).length()
        };
        const MAX_ANGULAR_ACCELERATION: f32 = degrees_to_radians(90.0); // rad/s^2
        settings.max_friction_torque = body2_inertia * MAX_ANGULAR_ACCELERATION;
        let motor = MotorSettings::new(ESpringMode::FrequencyAndDamping, 10.0, 2.0);
        (settings.twist_motor_settings, settings.swing_motor_settings) = (motor, motor);

        self.constraint = Some(add_constraint(context, &settings, body1, body2));
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        self.time += params.delta_time;

        let pause = self.time % 5.0 > 2.5;

        let Some(id) = self.constraint else { return };
        context.system.with_constraint_as(id, |c: &mut SwingTwistConstraint| {
            if pause {
                c.set_swing_motor_state(EMotorState::Off);
                c.set_twist_motor_state(EMotorState::Off);
            } else {
                c.set_swing_motor_state(EMotorState::Velocity);
                c.set_twist_motor_state(EMotorState::Velocity);
                c.set_target_angular_velocity_cs(Vec3::new(degrees_to_radians(180.0), 0.0, 0.0));
            }
        });
    }

    fn save_state(&self, _context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.save_binary_state(stream)
    }

    fn restore_state(&mut self, _context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.restore_binary_state(&mut StreamIn::without_factory(stream))
    }
}
