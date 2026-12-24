// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::{add_constraint, group};
use super::powered_hinge_constraint_test::{MOTOR_NAMES, MOTOR_STATES, choice, slider};
use crate::{CameraState, Error, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_math::{Quat, RVec3, Vec3, degrees_to_radians, std_max, std_min};
use rustyjolt_physics::*;
use std::sync::Arc;

const SWING_TYPES: [ESwingType; 2] = [ESwingType::Cone, ESwingType::Pyramid];
const AXIS_NAMES: [&str; 6] =
    ["Translation X", "Translation Y", "Translation Z", "Rotation X", "Rotation Y", "Rotation Z"];

/// Two boxes with a constraint that limits and drives each axis. The angles of the menu are in degrees.
pub struct SixDOFConstraintTest {
    settings: SixDOFConstraintSettings,
    swing_type: usize,
    limit_min: [f32; EAxis::NUM],
    limit_max: [f32; EAxis::NUM],
    enable_limits: [bool; EAxis::NUM],
    max_motor_acceleration: f32,
    runtime: Runtime,
    constraint: Option<ConstraintId>,
}

impl Default for SixDOFConstraintTest {
    fn default() -> Self {
        let mut settings = SixDOFConstraintSettings::default();
        (settings.axis_x1, settings.axis_x2) = (-Vec3::axis_y(), -Vec3::axis_y());
        (settings.axis_y1, settings.axis_y2) = (Vec3::axis_z(), Vec3::axis_z());
        settings.motor_settings = [MotorSettings::new(ESpringMode::FrequencyAndDamping, 10.0, 2.0); EAxis::NUM];
        Self {
            settings,
            swing_type: 0,
            limit_min: [0.0; EAxis::NUM],
            limit_max: [0.0; EAxis::NUM],
            enable_limits: [true; EAxis::NUM],
            max_motor_acceleration: 250.0,
            runtime: Runtime::default(),
            constraint: None,
        }
    }
}

/// The runtime settings. C++ keeps them in the constraint, so a restart resets them.
#[derive(Default)]
struct Runtime {
    motor_state: [usize; EAxis::NUM],
    target_velocity: [f32; 3],
    target_position: [f32; 3],
    target_angular_velocity: [f32; 3],
    target_orientation: [f32; 3],
    /// The orientation that the constraint has.
    applied_orientation: [f32; 3],
}

pub(super) fn radians(degrees: [f32; 3]) -> Vec3 {
    let [x, y, z] = degrees.map(degrees_to_radians);
    Vec3::new(x, y, z)
}

/// The target of the angle sliders. +/- 180 degrees is ambiguous, so it has a little bit of a margin.
pub(super) fn target_orientation(degrees: [f32; 3]) -> Quat {
    Quat::euler_angles(radians(degrees.map(|angle| std_min(std_max(angle, -179.99), 179.99))))
}

impl Sample for SixDOFConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        // Convert limits to settings class
        self.settings.swing_type = SWING_TYPES[self.swing_type];
        for (i, axis) in EAxis::ALL.into_iter().enumerate() {
            if self.enable_limits[i] {
                let convert = |v| if i < 3 { v } else { degrees_to_radians(v) };
                self.settings.set_limited_axis(axis, convert(self.limit_min[i]), convert(self.limit_max[i]));
            } else {
                self.settings.make_free_axis(axis);
            }
        }

        // Create group filter
        let filter = Arc::new(GroupFilterTable::new(0));

        // Create box
        const HALF_BOX_HEIGHT: f32 = 1.5;
        let position = RVec3::new(0.0, 25.0, 0.0);
        let box_shape = Shape::from(BoxShape::new(Vec3::new(0.5, HALF_BOX_HEIGHT, 0.25), DEFAULT_CONVEX_RADIUS, None)?);

        // Create static body
        let (identity, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        let mut body1 = BodyCreationSettings::new(box_shape.clone(), position, identity, motion, layer);
        body1.collision_group = group(&filter, 0, 0);
        let body1 = bodies.create_and_add_body(&body1, EActivation::DontActivate)?;

        // Create dynamic body
        let position2 = position - Vec3::new(0.0, 2.0 * HALF_BOX_HEIGHT, 0.0);
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let mut body2 = BodyCreationSettings::new(box_shape, position2, identity, motion, layer);
        body2.collision_group = group(&filter, 0, 0);
        body2.allow_sleeping = false;
        let body2 = bodies.create_and_add_body(&body2, EActivation::Activate)?;

        // Set constraint position
        self.settings.position1 = position - Vec3::new(0.0, HALF_BOX_HEIGHT, 0.0);
        self.settings.position2 = self.settings.position1;

        // Set force limits
        let lock = context.system.get_body_lock_interface().read(body2).expect("added above");
        let inverse_mass = lock.body().get_inverse_mass();
        drop(lock);
        for motor in &mut self.settings.motor_settings[..3] {
            motor.set_force_limit(self.max_motor_acceleration / inverse_mass);
        }

        // Create constraint
        self.constraint = Some(add_constraint(context, &self.settings, body1, body2));
        self.runtime = Runtime::default();
        Ok(())
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        camera.pos = RVec3::new(4.0, 30.0, 4.0);
        camera.forward = Vec3::new(-1.0, -1.0, -1.0).normalized();
    }

    /// The runtime settings of C++, which change the constraint.
    fn settings_changed(&mut self, context: &mut SampleContext) {
        let Some(id) = self.constraint else { return };
        let runtime = &mut self.runtime;
        context.system.with_constraint_as(id, |c: &mut SixDOFConstraint| {
            for (axis, &state) in EAxis::ALL.into_iter().zip(&runtime.motor_state) {
                c.set_motor_state(axis, MOTOR_STATES[state]);
            }
            let [x, y, z] = runtime.target_velocity;
            c.set_target_velocity_cs(Vec3::new(x, y, z));
            let [x, y, z] = runtime.target_position;
            c.set_target_position_cs(Vec3::new(x, y, z));
            c.set_target_angular_velocity_cs(radians(runtime.target_angular_velocity));
            // C++ sets it only when a slider moves, and the constraint clamps it to its limits
            if runtime.applied_orientation != runtime.target_orientation {
                runtime.applied_orientation = runtime.target_orientation;
                c.set_target_orientation_cs(target_orientation(runtime.target_orientation));
            }
        });
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        fn restart(setting: Setting<'_>) -> Setting<'_> {
            Setting { restart: true, ..setting }
        }
        let check = |name, value| restart(Setting { name, value: Value::Bool(value), restart: true });

        // C++ disables the runtime settings of a translation axis that cannot move
        let fixed: [bool; 3] = std::array::from_fn(|i| self.enable_limits[i] && self.limit_min[i] >= self.limit_max[i]);

        // Configuration settings (limits)
        let mut settings = vec![restart(choice("Swing Type", &mut self.swing_type, &["Cone", "Pyramid"]))];
        let limits = self.enable_limits.iter_mut().zip(&mut self.limit_min).zip(&mut self.limit_max);
        let mut springs = self.settings.limits_spring_settings.iter_mut();
        for (i, (((enable, min), max), axis)) in limits.zip(AXIS_NAMES).enumerate() {
            let (range, step) = if i < 3 { (5.0, 0.1) } else { (180.0, 1.0) };
            settings.push(check(format!("Enable Limits {axis}"), enable));
            settings.push(restart(slider(format!("Limit Min {axis}"), min, -range, range, step)));
            settings.push(restart(slider(format!("Limit Max {axis}"), max, -range, range, step)));
            if let Some(spring) = springs.next() {
                let name = format!("Limit Frequency {axis} (Hz)");
                settings.push(restart(slider(name, &mut spring.frequency, 0.0, 20.0, 0.1)));
                let name = format!("Limit Damping {axis}");
                settings.push(restart(slider(name, &mut spring.damping, 0.0, 2.0, 0.01)));
            }
        }

        // Configuration settings (other)
        for (value, axis) in self.settings.max_friction.iter_mut().zip(AXIS_NAMES) {
            settings.push(restart(slider(format!("Max Friction {axis}"), value, 0.0, 500.0, 1.0)));
        }
        let springs = self.settings.motor_settings.iter_mut().map(|motor| &mut motor.spring_settings);
        let (frequencies, dampings): (Vec<_>, Vec<_>) =
            springs.map(|spring| (&mut spring.frequency, &mut spring.damping)).unzip();
        for (frequency, axis) in frequencies.into_iter().zip(AXIS_NAMES) {
            settings.push(restart(slider(format!("Motor Frequency {axis} (Hz)"), frequency, 0.0, 20.0, 0.1)));
        }
        for (damping, axis) in dampings.into_iter().zip(AXIS_NAMES) {
            settings.push(restart(slider(format!("Motor Damping {axis}"), damping, 0.0, 2.0, 0.01)));
        }
        let acceleration = &mut self.max_motor_acceleration;
        settings.push(restart(slider("Motor Max Acceleration (m/s^2)", acceleration, 0.0, 250.0, 1.0)));

        // Runtime settings
        let runtime = &mut self.runtime;
        let [x, y, z, rx, ry, rz] = AXIS_NAMES;
        let (translation, rotation) = runtime.motor_state.split_at_mut(3);
        let values = translation.iter_mut().zip(&mut runtime.target_velocity).zip(&mut runtime.target_position);
        for (((motor, velocity), position), (axis, fixed)) in values.zip([x, y, z].into_iter().zip(fixed)) {
            if !fixed {
                settings.push(choice(format!("Motor {axis}"), motor, &MOTOR_NAMES));
                settings.push(slider(format!("Target Velocity {axis}"), velocity, -10.0, 10.0, 0.1));
                settings.push(slider(format!("Target Position {axis}"), position, -10.0, 10.0, 0.1));
            }
        }
        let values = rotation.iter_mut().zip(&mut runtime.target_angular_velocity).zip(&mut runtime.target_orientation);
        for (((motor, velocity), position), axis) in values.zip([rx, ry, rz]) {
            settings.push(choice(format!("Motor {axis}"), motor, &MOTOR_NAMES));
            settings.push(slider(format!("Target Velocity {axis}"), velocity, -90.0, 90.0, 1.0));
            settings.push(slider(format!("Target Position {axis}"), position, -180.0, 180.0, 1.0));
        }
        settings
    }
}
