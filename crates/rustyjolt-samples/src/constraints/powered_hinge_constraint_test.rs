// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, group};
use crate::{Error, PreUpdateParams, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_math::{Color, Quat, RVec3, Vec3, degrees_to_radians, radians_to_degrees};
use rustyjolt_physics::*;
use std::sync::Arc;

pub(super) const MOTOR_STATES: [EMotorState; 4] =
    [EMotorState::Off, EMotorState::Velocity, EMotorState::Position, EMotorState::PositionAndVelocity];
pub(super) const MOTOR_NAMES: [&str; 4] = ["Off", "Velocity", "Position", "PositionAndVelocity"];
pub(super) const SPRING_MODES: [ESpringMode; 3] = [
    ESpringMode::FrequencyAndDamping,
    ESpringMode::StiffnessAndDamping,
    ESpringMode::MassNormalizedStiffnessAndDamping,
];
pub(super) const SPRING_NAMES: [&str; 3] = ["FrequencyAndDamping", "StiffnessAndDamping", "NormStiffAndDamp"];

/// A slider that changes the running sample.
pub(super) fn slider<'a>(name: impl Into<String>, value: &'a mut f32, min: f32, max: f32, step: f32) -> Setting<'a> {
    Setting { name: name.into(), value: Value::Float { value, min, max, step }, restart: false }
}

/// A list of names.
pub(super) fn choice<'a>(name: impl Into<String>, value: &'a mut usize, names: &'a [&'a str]) -> Setting<'a> {
    Setting { name: name.into(), value: Value::Choice { value, names }, restart: false }
}

/// The slider "Damping Ratio" of C++ writes the damping of the stiffness modes, and the ratio stays 1. This fault of C++
/// is copied.
pub(super) fn copy_damping_ratio(slider: &mut [f32; 2], damping: &mut f32) {
    if slider[0] != slider[1] {
        slider[1] = slider[0];
        *damping = slider[0];
    }
}

/// A box that a motor turns around a hinge. The angles of the menu are in degrees.
pub struct PoweredHingeConstraintTest {
    motor_state: usize,
    target_angle: f32,
    target_angular_velocity: f32,
    max_angular_acceleration: f32,
    max_friction_angular_acceleration: f32,
    spring_mode: usize,
    frequency: f32,
    /// The value of the slider "Damping Ratio" and the one that was last seen, see [`copy_damping_ratio`].
    damping_ratio: [f32; 2],
    stiffness: f32,
    damping: f32,
    constraint: Option<ConstraintId>,
    body2: BodyID,
    inertia_body2_as_seen_from_constraint: f32,
}

impl Default for PoweredHingeConstraintTest {
    fn default() -> Self {
        Self {
            motor_state: 1,
            target_angle: 0.0,
            target_angular_velocity: 25.0,
            max_angular_acceleration: 3600.0,
            max_friction_angular_acceleration: 0.0,
            spring_mode: 0,
            frequency: 2.0,
            damping_ratio: [1.0; 2],
            stiffness: 150.0,
            damping: 25.0,
            constraint: None,
            body2: BodyID::default(),
            inertia_body2_as_seen_from_constraint: 0.0,
        }
    }
}

impl Sample for PoweredHingeConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        self.damping_ratio = [1.0; 2]; // The menu of C++ starts from a value that never changes

        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        // Create group filter
        let filter = Arc::new(GroupFilterTable::new(0));

        // Create box
        const BOX_SIZE: f32 = 4.0;
        let box_shape = Shape::from(BoxShape::new(Vec3::replicate(0.5 * BOX_SIZE), DEFAULT_CONVEX_RADIUS, None)?);

        let body1_position = RVec3::new(0.0, 10.0, 0.0);
        let (identity, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        let mut body1 = BodyCreationSettings::new(box_shape.clone(), body1_position, identity, motion, layer);
        body1.collision_group = group(&filter, 0, 0);
        let body1 = bodies.create_and_add_body(&body1, EActivation::DontActivate)?;

        let body2_position = body1_position + Vec3::new(BOX_SIZE, 0.0, 0.0);
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let mut body2 = BodyCreationSettings::new(box_shape, body2_position, identity, motion, layer);
        body2.collision_group = group(&filter, 0, 0);
        body2.linear_damping = 0.0;
        body2.angular_damping = 0.0;
        body2.allow_sleeping = false;
        self.body2 = bodies.create_and_add_body(&body2, EActivation::Activate)?;

        let constraint_position = body1_position + Vec3::new(0.5 * BOX_SIZE, 0.0, 0.5 * BOX_SIZE);

        let mut settings = HingeConstraintSettings::default();
        (settings.point1, settings.point2) = (constraint_position, constraint_position);
        (settings.hinge_axis1, settings.hinge_axis2) = (Vec3::axis_y(), Vec3::axis_y());
        (settings.normal_axis1, settings.normal_axis2) = (Vec3::axis_x(), Vec3::axis_x());
        self.constraint = Some(add_constraint(context, &settings, body1, self.body2));

        // Calculate inertia of body 2 as seen from the constraint
        let lock = context.system.get_body_lock_interface().read(self.body2).expect("added above");
        let mut body2_inertia_from_constraint = MassProperties {
            mass: 1.0 / lock.body().get_inverse_mass(),
            inertia: lock.body().get_local_space_inverse_inertia().inversed_3x3(),
        };
        body2_inertia_from_constraint.translate(Vec3::from(body2_position - constraint_position));
        self.inertia_body2_as_seen_from_constraint = (body2_inertia_from_constraint.inertia * Vec3::axis_y()).length();
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let Some(id) = self.constraint else { return };
        let inertia = self.inertia_body2_as_seen_from_constraint;
        context.system.with_constraint_as(id, |constraint: &mut HingeConstraint| {
            // Torque = Inertia * Angular Acceleration (alpha)
            let max_angular_acceleration = degrees_to_radians(self.max_angular_acceleration);
            constraint.get_motor_settings_mut().set_torque_limit(inertia * max_angular_acceleration);
            constraint.set_motor_state(MOTOR_STATES[self.motor_state]);
            constraint.set_target_angular_velocity(degrees_to_radians(self.target_angular_velocity));
            constraint.set_target_angle(degrees_to_radians(self.target_angle));
            constraint.set_max_friction_torque(inertia * degrees_to_radians(self.max_friction_angular_acceleration));
            let mode = SPRING_MODES[self.spring_mode];
            let spring = &mut constraint.get_motor_settings_mut().spring_settings;
            spring.mode = mode;
            (spring.frequency, spring.damping) = match mode {
                ESpringMode::FrequencyAndDamping => (self.frequency, 1.0),
                // Make the stiffness mass independent to avoid having to work with really large numbers
                ESpringMode::StiffnessAndDamping => (inertia * self.stiffness, inertia * self.damping),
                ESpringMode::MassNormalizedStiffnessAndDamping => (self.stiffness, self.damping),
            };
        });

        // Draw state
        let angle = context.system.with_constraint_and_bodies(id, |constraint: &mut HingeConstraint, body1, body2| {
            constraint.get_current_angle(body1, body2)
        });
        let lock = context.system.get_body_lock_interface().read(self.body2).expect("lives as long as the world");
        let body = lock.body();
        let text = format!(
            "Angle: {:.1} deg, Velocity: {:.1} deg/s",
            f64::from(radians_to_degrees(angle.expect("lives as long as the world"))),
            f64::from(radians_to_degrees(body.get_angular_velocity().get_y()))
        );
        context.renderer.draw_text_3d(body.get_position(), &text, Color::WHITE, 1.0);
    }

    fn settings_changed(&mut self, _context: &mut SampleContext) {
        copy_damping_ratio(&mut self.damping_ratio, &mut self.damping);
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        vec![
            choice("Motor", &mut self.motor_state, &MOTOR_NAMES),
            slider("Target Angle (deg)", &mut self.target_angle, -180.0, 180.0, 1.0),
            slider("Target Angular Velocity (deg/s)", &mut self.target_angular_velocity, -90.0, 90.0, 1.0),
            slider("Max Angular Acceleration (deg/s^2)", &mut self.max_angular_acceleration, 0.0, 3600.0, 10.0),
            choice("SpringMode", &mut self.spring_mode, &SPRING_NAMES),
            slider("Frequency (Hz)", &mut self.frequency, 0.0, 20.0, 0.1),
            slider("Damping Ratio", &mut self.damping_ratio[0], 0.0, 2.0, 0.01),
            slider("Stiffness", &mut self.stiffness, 0.0, 200.0, 0.1),
            slider("Damping", &mut self.damping, 0.0, 100.0, 0.1),
            slider(
                "Max Friction Angular Acceleration (deg/s^2)",
                &mut self.max_friction_angular_acceleration,
                0.0,
                90.0,
                1.0,
            ),
        ]
    }
}
