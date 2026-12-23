// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::point_constraint_test::add_constraint;
use super::powered_hinge_constraint_test::{MOTOR_NAMES, MOTOR_STATES, choice, slider};
use crate::{Error, PreUpdateParams, Sample, SampleContext, Setting, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3, cos, sin};
use rustyjolt_physics::*;
use std::sync::Arc;

const ROTATION_TYPES: [EPathRotationConstraintType; 6] = [
    EPathRotationConstraintType::Free,
    EPathRotationConstraintType::ConstrainAroundTangent,
    EPathRotationConstraintType::ConstrainAroundNormal,
    EPathRotationConstraintType::ConstrainAroundBinormal,
    EPathRotationConstraintType::ConstrainToPath,
    EPathRotationConstraintType::FullyConstrained,
];

/// Bodies that follow a spiral and a circle.
pub struct PathConstraintTest {
    orientation_type: usize,
    motor_state: usize,
    target_velocity: f32,
    target_path_fraction: f32,
    max_motor_acceleration: f32,
    frequency: f32,
    damping: f32,
    max_friction_acceleration: f32,
    /// The largest fraction of the first path.
    max_fraction: f32,
    /// The constraints with their body 2.
    constraints: Vec<(ConstraintId, BodyID)>,
}

impl Default for PathConstraintTest {
    fn default() -> Self {
        Self {
            orientation_type: 0,
            motor_state: 0,
            target_velocity: 0.0,
            target_path_fraction: 0.0,
            max_motor_acceleration: 20.0,
            frequency: 2.0,
            damping: 1.0,
            max_friction_acceleration: 0.0,
            max_fraction: 0.0,
            constraints: Vec::new(),
        }
    }
}

/// A path through all positions but the first and last.
fn hermite_path(positions: &[Vec3], is_looping: bool) -> Arc<PathConstraintPathHermite> {
    let mut path = PathConstraintPathHermite { is_looping, ..Default::default() };
    let normal = Vec3::new(0.0, 1.0, 0.0);
    for p in positions.windows(3) {
        let tangent = 0.5 * (p[2] - p[0]);
        path.add_point(p[1], tangent, normal);
    }
    Arc::new(path)
}

impl Sample for PathConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();

        // Create spiral path
        let mut positions = Vec::new();
        let mut a = -0.1 * JPH_PI;
        while a < 4.0 * JPH_PI {
            positions.push(Vec3::new(5.0 * cos(a), -a, 5.0 * sin(a)));
            a += 0.1 * JPH_PI;
        }
        let spiral = hermite_path(&positions, false);
        self.max_fraction = spiral.get_path_max_fraction();

        // Create circular path
        let positions: Vec<Vec3> = (-1..11)
            .map(|i| {
                let a = 2.0 * JPH_PI * i as f32 / 10.0;
                Vec3::new(5.0 * cos(a), 0.0, 5.0 * sin(a))
            })
            .collect();
        let circle = hermite_path(&positions, true);

        let identity = Quat::identity();
        let tilted = Quat::rotation(Vec3::axis_x(), -0.1 * JPH_PI);
        for (path, base_position, body_position, path_position, path_rotation) in [
            (spiral, RVec3::new(-10.0, 1.0, 0.0), RVec3::new(-5.0, 15.0, 0.0), Vec3::new(0.0, 15.0, 0.0), identity),
            (circle, RVec3::new(10.0, 1.0, 0.0), RVec3::new(15.0, 5.0, 0.0), Vec3::new(0.0, 5.0, 0.0), tilted),
        ] {
            // Dynamic base plate to which the path attaches
            let shape = BoxShape::new(Vec3::new(5.0, 0.5, 5.0), DEFAULT_CONVEX_RADIUS, None)?;
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let body1 = BodyCreationSettings::new(shape, base_position, identity, motion, layer);
            let body1 = bodies.create_and_add_body(&body1, EActivation::Activate)?;

            // Dynamic body attached to the path
            let shape = BoxShape::new(Vec3::new(0.5, 1.0, 2.0), DEFAULT_CONVEX_RADIUS, None)?;
            let mut body2 = BodyCreationSettings::new(shape, body_position, identity, motion, layer);
            body2.allow_sleeping = false;
            let body2 = bodies.create_and_add_body(&body2, EActivation::Activate)?;

            // Create path constraint
            let settings = PathConstraintSettings {
                path: Some(path),
                path_position,
                path_rotation,
                rotation_constraint_type: ROTATION_TYPES[self.orientation_type],
                ..Default::default()
            };
            self.constraints.push((add_constraint(context, &settings, body1, body2), body2));
        }
        // C++ keeps these in the constraints, so a restart resets them
        (self.motor_state, self.target_velocity, self.target_path_fraction) = (0, 0.0, 0.0);
        Ok(())
    }

    /// The runtime settings of C++ that change the constraints.
    fn settings_changed(&mut self, context: &mut SampleContext) {
        for &(id, _) in &self.constraints {
            context.system.with_constraint_as(id, |c: &mut PathConstraint| {
                c.set_position_motor_state(MOTOR_STATES[self.motor_state]);
                c.set_target_velocity(self.target_velocity);
                c.set_target_path_fraction(self.target_path_fraction);
            });
        }
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        for &(id, body2) in &self.constraints {
            let lock = context.system.get_body_lock_interface().read(body2).expect("lives as long as the world");
            let inverse_mass = lock.body().get_inverse_mass();
            drop(lock);
            context.system.with_constraint_as(id, |c: &mut PathConstraint| {
                let motor = c.get_position_motor_settings_mut();
                motor.set_force_limit(self.max_motor_acceleration / inverse_mass); // F = m * a
                motor.spring_settings.frequency = self.frequency;
                motor.spring_settings.damping = self.damping;
                c.set_max_friction_force(self.max_friction_acceleration / inverse_mass);
            });
        }
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let names = &["Free", "Tangent", "Normal", "Binormal", "Path", "Full"];
        let orientation = choice("Rotation Constraint", &mut self.orientation_type, names);
        vec![
            Setting { restart: true, ..orientation },
            choice("Motor", &mut self.motor_state, &MOTOR_NAMES),
            slider("Target Velocity (m/s)", &mut self.target_velocity, -10.0, 10.0, 0.1),
            slider("Target Path Fraction", &mut self.target_path_fraction, 0.0, self.max_fraction, 0.1),
            slider("Max Acceleration (m/s^2)", &mut self.max_motor_acceleration, 0.0, 100.0, 1.0),
            slider("Frequency (Hz)", &mut self.frequency, 0.0, 20.0, 0.1),
            slider("Damping", &mut self.damping, 0.0, 2.0, 0.01),
            slider("Max Friction Acceleration (m/s^2)", &mut self.max_friction_acceleration, 0.0, 10.0, 0.1),
        ]
    }
}
