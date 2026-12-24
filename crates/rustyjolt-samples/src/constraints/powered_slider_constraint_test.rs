// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, group};
use super::powered_hinge_constraint_test::{
    MOTOR_NAMES, MOTOR_STATES, SPRING_MODES, SPRING_NAMES, choice, copy_damping_ratio, slider,
};
use crate::{Error, PreUpdateParams, Sample, SampleContext, Setting, layers};
use rustyjolt_math::{Color, Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// A box that a motor moves along a slider.
pub struct PoweredSliderConstraintTest {
    motor_state: usize,
    target_position: f32,
    target_velocity: f32,
    max_motor_acceleration: f32,
    max_friction_acceleration: f32,
    spring_mode: usize,
    frequency: f32,
    /// The value of the slider "Damping Ratio" and the one that was last seen, see [`copy_damping_ratio`].
    damping_ratio: [f32; 2],
    stiffness: f32,
    damping: f32,
    body2: BodyID,
    constraint: Option<ConstraintId>,
}

impl Default for PoweredSliderConstraintTest {
    fn default() -> Self {
        Self {
            motor_state: 1,
            target_position: 0.0,
            target_velocity: 1.0,
            max_motor_acceleration: 250.0,
            max_friction_acceleration: 0.0,
            spring_mode: 0,
            frequency: 2.0,
            damping_ratio: [1.0; 2],
            stiffness: 150.0,
            damping: 25.0,
            body2: BodyID::default(),
            constraint: None,
        }
    }
}

impl Sample for PoweredSliderConstraintTest {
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

        let mut position = RVec3::new(0.0, 10.0, 0.0);
        let (identity, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        let mut body1 = BodyCreationSettings::new(box_shape.clone(), position, identity, motion, layer);
        body1.collision_group = group(&filter, 0, 0);
        let body1 = bodies.create_and_add_body(&body1, EActivation::DontActivate)?;

        position += Vec3::new(BOX_SIZE + 10.0, 0.0, 0.0);
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let mut body2 = BodyCreationSettings::new(box_shape, position, identity, motion, layer);
        body2.collision_group = group(&filter, 0, 0);
        body2.linear_damping = 0.0;
        body2.allow_sleeping = false;
        self.body2 = bodies.create_and_add_body(&body2, EActivation::Activate)?;

        let mut settings = SliderConstraintSettings { auto_detect_point: true, ..Default::default() };
        settings.set_slider_axis(Vec3::axis_x());
        settings.limits_min = -5.0;
        settings.limits_max = 100.0;

        self.constraint = Some(add_constraint(context, &settings, body1, self.body2));
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        let Some(id) = self.constraint else { return };
        let locks = context.system.get_body_lock_interface();
        let inverse_mass = locks.read(self.body2).expect("lives as long as the world").body().get_inverse_mass();
        context.system.with_constraint_as(id, |constraint: &mut SliderConstraint| {
            let motor = constraint.get_motor_settings_mut();
            motor.set_force_limit(self.max_motor_acceleration / inverse_mass); // F = m * a
            motor.spring_settings.frequency = self.frequency;
            motor.spring_settings.damping = self.damping;
            constraint.set_motor_state(MOTOR_STATES[self.motor_state]);
            constraint.set_target_velocity(self.target_velocity);
            constraint.set_target_position(self.target_position);
            constraint.set_max_friction_force(self.max_friction_acceleration / inverse_mass);
            let mode = SPRING_MODES[self.spring_mode];
            let spring = &mut constraint.get_motor_settings_mut().spring_settings;
            spring.mode = mode;
            (spring.frequency, spring.damping) = match mode {
                ESpringMode::FrequencyAndDamping => (self.frequency, 1.0),
                // Make the stiffness mass independent to avoid having to work with really large numbers
                ESpringMode::StiffnessAndDamping => (self.stiffness / inverse_mass, self.damping / inverse_mass),
                ESpringMode::MassNormalizedStiffnessAndDamping => (self.stiffness, self.damping),
            };
        });

        // Draw state
        let position =
            context.system.with_constraint_and_bodies(id, |constraint: &mut SliderConstraint, body1, body2| {
                constraint.get_current_position(body1, body2)
            });
        let lock = locks.read(self.body2).expect("lives as long as the world");
        let body = lock.body();
        let text = format!(
            "Position: {:.1}, Velocity: {:.1} m/s",
            f64::from(position.expect("lives as long as the world")),
            f64::from(body.get_linear_velocity().get_x())
        );
        context.renderer.draw_text_3d(body.get_position(), &text, Color::WHITE, 1.0);
    }

    fn settings_changed(&mut self, _context: &mut SampleContext) {
        copy_damping_ratio(&mut self.damping_ratio, &mut self.damping);
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        vec![
            choice("Motor", &mut self.motor_state, &MOTOR_NAMES),
            slider("Target Position (m)", &mut self.target_position, -5.0, 20.0, 0.1),
            slider("Target Velocity (m/s)", &mut self.target_velocity, -10.0, 10.0, 0.1),
            slider("Max Acceleration (m/s^2)", &mut self.max_motor_acceleration, 0.0, 250.0, 1.0),
            choice("SpringMode", &mut self.spring_mode, &SPRING_NAMES),
            slider("Frequency (Hz)", &mut self.frequency, 0.0, 20.0, 0.1),
            slider("Damping Ratio", &mut self.damping_ratio[0], 0.0, 2.0, 0.01),
            slider("Stiffness", &mut self.stiffness, 0.0, 200.0, 0.1),
            slider("Damping", &mut self.damping, 0.0, 100.0, 0.1),
            slider("Max Friction Acceleration (m/s^2)", &mut self.max_friction_acceleration, 0.0, 10.0, 0.1),
        ]
    }
}
