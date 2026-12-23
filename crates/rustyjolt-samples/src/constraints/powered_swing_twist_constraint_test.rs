// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, group};
use super::powered_hinge_constraint_test::{MOTOR_NAMES, MOTOR_STATES, choice, slider};
use crate::{CameraState, Error, PreUpdateParams, Sample, SampleContext, Setting, layers};
use rustyjolt_math::{Quat, RVec3, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use std::sync::Arc;

/// Two boxes whose joint has motors for swing and twist. The angles of the menu are in degrees.
pub struct PoweredSwingTwistConstraintTest {
    body_rotation: [[f32; 3]; 2],
    swing_motor_state: usize,
    twist_motor_state: usize,
    target_velocity_cs: [f32; 3],
    target_orientation_cs: [f32; 3],
    max_angular_acceleration: f32,
    max_friction_angular_acceleration: f32,
    normal_half_cone_angle: f32,
    plane_half_cone_angle: f32,
    twist_min_angle: f32,
    twist_max_angle: f32,
    frequency: f32,
    damping: f32,
    constraint: Option<ConstraintId>,
    inertia_body2_as_seen_from_constraint: f32,
}

impl Default for PoweredSwingTwistConstraintTest {
    fn default() -> Self {
        Self {
            body_rotation: [[0.0; 3]; 2],
            swing_motor_state: 1,
            twist_motor_state: 1,
            target_velocity_cs: [90.0, 0.0, 0.0],
            target_orientation_cs: [0.0; 3],
            max_angular_acceleration: 36000.0,
            max_friction_angular_acceleration: 0.0,
            normal_half_cone_angle: 60.0,
            plane_half_cone_angle: 45.0,
            twist_min_angle: -180.0,
            twist_max_angle: 180.0,
            frequency: 10.0,
            damping: 2.0,
            constraint: None,
            inertia_body2_as_seen_from_constraint: 0.0,
        }
    }
}

fn radians(degrees: [f32; 3]) -> Vec3 {
    let [x, y, z] = degrees.map(degrees_to_radians);
    Vec3::new(x, y, z)
}

impl Sample for PoweredSwingTwistConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        // Create group filter
        let filter = Arc::new(GroupFilterTable::new(0));

        const HALF_BOX_HEIGHT: f32 = 1.5;
        let box_shape = Shape::from(BoxShape::new(Vec3::new(0.25, HALF_BOX_HEIGHT, 0.5), DEFAULT_CONVEX_RADIUS, None)?);

        let body1_rotation = Quat::euler_angles(radians(self.body_rotation[0]));
        let body2_rotation = Quat::euler_angles(radians(self.body_rotation[1])) * body1_rotation;

        let body1_position = RVec3::new(0.0, 20.0, 0.0);
        let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
        let mut body1 = BodyCreationSettings::new(box_shape.clone(), body1_position, body1_rotation, motion, layer);
        body1.collision_group = group(&filter, 0, 0);
        let body1 = bodies.create_and_add_body(&body1, EActivation::DontActivate)?;

        let constraint_position = body1_position + body1_rotation * Vec3::new(0.0, -HALF_BOX_HEIGHT, 0.0);

        let body2_position = constraint_position + body2_rotation * Vec3::new(0.0, -HALF_BOX_HEIGHT, 0.0);
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let mut body2 = BodyCreationSettings::new(box_shape, body2_position, body2_rotation, motion, layer);
        body2.collision_group = group(&filter, 0, 0);
        body2.linear_damping = 0.0;
        body2.angular_damping = 0.0;
        body2.allow_sleeping = false;
        let body2 = bodies.create_and_add_body(&body2, EActivation::Activate)?;

        let mut settings = SwingTwistConstraintSettings {
            normal_half_cone_angle: degrees_to_radians(self.normal_half_cone_angle),
            plane_half_cone_angle: degrees_to_radians(self.plane_half_cone_angle),
            ..Default::default()
        };
        settings.twist_min_angle = degrees_to_radians(self.twist_min_angle);
        settings.twist_max_angle = degrees_to_radians(self.twist_max_angle);
        (settings.position1, settings.position2) = (constraint_position, constraint_position);
        let twist_axis = -body1_rotation.rotate_axis_y();
        (settings.twist_axis1, settings.twist_axis2) = (twist_axis, twist_axis);
        let plane_axis = body1_rotation.rotate_axis_x();
        (settings.plane_axis1, settings.plane_axis2) = (plane_axis, plane_axis);

        self.constraint = Some(add_constraint(context, &settings, body1, body2));

        // Calculate inertia along the axis of the box, so that the acceleration of the motor / friction are correct for
        // twist
        let lock = context.system.get_body_lock_interface().read(body2).expect("added above");
        let body2_inertia = lock.body().get_local_space_inverse_inertia().inversed_3x3();
        self.inertia_body2_as_seen_from_constraint = (body2_inertia * Vec3::axis_y()).length();
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let Some(id) = self.constraint else { return };
        let inertia = self.inertia_body2_as_seen_from_constraint;
        context.system.with_constraint_as(id, |c: &mut SwingTwistConstraint| {
            // Torque = Inertia * Angular Acceleration (alpha)
            c.set_max_friction_torque(inertia * degrees_to_radians(self.max_friction_angular_acceleration));
            c.set_normal_half_cone_angle(degrees_to_radians(self.normal_half_cone_angle));
            c.set_plane_half_cone_angle(degrees_to_radians(self.plane_half_cone_angle));
            c.set_twist_min_angle(degrees_to_radians(self.twist_min_angle));
            c.set_twist_max_angle(degrees_to_radians(self.twist_max_angle));
            c.set_swing_motor_state(MOTOR_STATES[self.swing_motor_state]);
            c.set_twist_motor_state(MOTOR_STATES[self.twist_motor_state]);
            c.set_target_angular_velocity_cs(radians(self.target_velocity_cs));
            c.set_target_orientation_cs(Quat::euler_angles(radians(self.target_orientation_cs)));
            let torque_limit = inertia * degrees_to_radians(self.max_angular_acceleration);
            let swing = c.get_swing_motor_settings_mut();
            swing.set_torque_limit(torque_limit);
            swing.spring_settings.frequency = self.frequency;
            swing.spring_settings.damping = self.damping;
            let twist = c.get_twist_motor_settings_mut();
            twist.set_torque_limit(torque_limit);
            twist.spring_settings.frequency = self.frequency;
            twist.spring_settings.damping = self.damping;
        });
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        camera.pos = RVec3::new(4.0, 25.0, 4.0);
        camera.forward = Vec3::new(-1.0, -1.0, -1.0).normalized();
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let mut settings = Vec::new();
        for (body, rotation) in self.body_rotation.iter_mut().enumerate() {
            for (value, axis) in rotation.iter_mut().zip(["X", "Y", "Z"]) {
                let name = format!("Body {} Rotation {axis} (deg)", body + 1);
                settings.push(Setting { restart: true, ..slider(name, value, -180.0, 180.0, 1.0) });
            }
        }
        settings.extend([
            slider("Min Twist Angle (deg)", &mut self.twist_min_angle, -180.0, 180.0, 1.0),
            slider("Max Twist Angle (deg)", &mut self.twist_max_angle, -180.0, 180.0, 1.0),
            slider("Normal Half Cone Angle (deg)", &mut self.normal_half_cone_angle, 0.0, 180.0, 1.0),
            slider("Plane Half Cone Angle (deg)", &mut self.plane_half_cone_angle, 0.0, 180.0, 1.0),
            choice("Swing Motor", &mut self.swing_motor_state, &MOTOR_NAMES),
            choice("Twist Motor", &mut self.twist_motor_state, &MOTOR_NAMES),
        ]);
        let labels = ["Twist", "Plane", "Normal"];
        for (value, label) in self.target_velocity_cs.iter_mut().zip(labels) {
            settings.push(slider(format!("Target Angular Velocity {label} (deg/s)"), value, -90.0, 90.0, 1.0));
        }
        for (value, label) in self.target_orientation_cs.iter_mut().zip(labels) {
            // +/- 180 degrees is ambiguous, so add a little bit of a margin
            settings.push(slider(format!("Target Angle {label} (deg)"), value, -179.99, 179.99, 1.0));
        }
        let acceleration = &mut self.max_angular_acceleration;
        settings.extend([
            slider("Max Angular Acceleration (deg/s^2)", acceleration, 0.0, 36000.0, 100.0),
            slider("Frequency (Hz)", &mut self.frequency, 0.0, 20.0, 0.1),
            slider("Damping", &mut self.damping, 0.0, 2.0, 0.01),
            slider(
                "Max Friction Angular Acceleration (deg/s^2)",
                &mut self.max_friction_angular_acceleration,
                0.0,
                900.0,
                1.0,
            ),
        ]);
        settings
    }
}
