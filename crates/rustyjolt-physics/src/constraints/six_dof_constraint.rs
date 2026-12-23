// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{JPH_PI, Mat44, Quat, Vec3, Vec4, clamp, std_max};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::array::from_fn;
use std::io::Result;
use std::sync::Arc;

/// Limits each of the 6 degrees of freedom on its own.
///
/// The motors of the translation work in the space of the constraint of body 1, those of the rotation in that of body 2.
///
/// The saved state has the motors and their targets, but not the limits, the friction, the springs and the settings of the motors.
#[derive(Clone)]
pub struct SixDOFConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
    local_space_position1: Vec3,
    local_space_position2: Vec3,
    constraint_to_body1: Quat,
    constraint_to_body2: Quat,
    /// A bit for each axis.
    free_axes: u8,
    /// A bit for each axis.
    fixed_axes: u8,
    /// If a motor or friction of the translation is on. As in C++, a change of the limits does not change this.
    translation_motor_active: bool,
    /// The same for the rotation.
    rotation_motor_active: bool,
    /// If a limit of the translation is soft.
    has_spring_limits: bool,
    limit_min: [f32; EAxis::NUM],
    limit_max: [f32; EAxis::NUM],
    limits_spring_settings: [SpringSettings; EAxis::NUM_TRANSLATION],
    motor_settings: [MotorSettings; EAxis::NUM],
    max_friction: [f32; EAxis::NUM],
    motor_state: [EMotorState; EAxis::NUM],
    target_velocity: Vec3,
    target_angular_velocity: Vec3,
    target_position: Vec3,
    target_orientation: Quat,
    bodies: SolverBodies,
    /// The axes in world space.
    translation_axes: [Vec3; 3],
    rotation_axes: [Vec3; 3],
    /// The distance along each axis at the start of the step.
    displacement: [f32; 3],
    /// The translation: one part for each axis, or `point_part` when all are fixed.
    translation_parts: [AxisConstraintPart; 3],
    point_part: PointConstraintPart,
    /// The rotation: this part, or `rotation_part` when all axes are fixed.
    swing_twist_part: SwingTwistConstraintPart,
    rotation_part: RotationEulerConstraintPart,
    /// The motors or the friction.
    motor_translation_parts: [AxisConstraintPart; 3],
    motor_rotation_parts: [AngleConstraintPart; 3],
}

impl SixDOFConstraint {
    const TRANSLATION: u8 = 0b000111;
    const ROTATION: u8 = 0b111000;

    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &SixDOFConstraintSettings) -> Self {
        let constraint_to_body = |x: Vec3, y: Vec3| {
            let columns = [x, y, x.cross(y)].map(|axis| Vec4::from_vec3(axis, 0.0));
            Mat44::new(columns[0], columns[1], columns[2], Vec4::new(0.0, 0.0, 0.0, 1.0)).get_quaternion()
        };
        let mut constraint_to_body1 = constraint_to_body(settings.axis_x1, settings.axis_y1);
        let mut constraint_to_body2 = constraint_to_body(settings.axis_x2, settings.axis_y2);
        let (mut position1, mut position2) = (settings.position1, settings.position2);
        if settings.space == EConstraintSpace::WorldSpace {
            position1 = body1.get_inverse_center_of_mass_transform() * position1;
            position2 = body2.get_inverse_center_of_mass_transform() * position2;
            constraint_to_body1 = body1.get_rotation().conjugated() * constraint_to_body1;
            constraint_to_body2 = body2.get_rotation().conjugated() * constraint_to_body2;
        }
        let mut constraint = Self {
            base: ConstraintBase::new(settings.base()),
            body1: body1.get_id(),
            body2: body2.get_id(),
            local_space_position1: Vec3::from(position1),
            local_space_position2: Vec3::from(position2),
            constraint_to_body1,
            constraint_to_body2,
            free_axes: 0,
            fixed_axes: 0,
            translation_motor_active: false,
            rotation_motor_active: false,
            has_spring_limits: false,
            limit_min: settings.limit_min,
            limit_max: settings.limit_max,
            limits_spring_settings: settings.limits_spring_settings,
            motor_settings: settings.motor_settings,
            max_friction: settings.max_friction,
            motor_state: Default::default(),
            target_velocity: Vec3::zero(),
            target_angular_velocity: Vec3::zero(),
            target_position: Vec3::zero(),
            target_orientation: Quat::identity(),
            bodies: SolverBodies::default(),
            translation_axes: Default::default(),
            rotation_axes: Default::default(),
            displacement: Default::default(),
            translation_parts: Default::default(),
            point_part: Default::default(),
            swing_twist_part: Default::default(),
            rotation_part: Default::default(),
            motor_translation_parts: Default::default(),
            motor_rotation_parts: Default::default(),
        };
        constraint.swing_twist_part.set_swing_type(settings.swing_type);
        constraint.update_translation_limits();
        constraint.update_rotation_limits();
        constraint.update_fixed_free_axes();
        constraint.cache_has_spring_limits();
        constraint.cache_translation_motor_active(); // The friction
        constraint.cache_rotation_motor_active();
        constraint
    }

    fn update_translation_limits(&mut self) {
        for i in 0..3 {
            if self.limit_min[i] > self.limit_max[i] {
                (self.limit_min[i], self.limit_max[i]) = (0.0, 0.0);
            }
        }
    }

    fn update_rotation_limits(&mut self) {
        let (min, max) = (&mut self.limit_min, &mut self.limit_max);
        if self.swing_twist_part.get_swing_type() == ESwingType::Cone {
            // A cone is symmetric
            for i in 4..6 {
                max[i] = std_max(0.0, max[i]);
                min[i] = -max[i];
            }
        }
        for i in 3..6 {
            min[i] = clamp(min[i], -JPH_PI, JPH_PI);
            max[i] = clamp(max[i], -JPH_PI, JPH_PI);
            if min[i] > max[i] {
                (min[i], max[i]) = (0.0, 0.0);
            }
        }
        self.swing_twist_part.set_limits(min[3], max[3], min[4], max[4], min[5], max[5]);
    }

    fn update_fixed_free_axes(&mut self) {
        let old = (self.free_axes, self.fixed_axes);
        (self.free_axes, self.fixed_axes) = (0, 0);
        for i in 0..EAxis::NUM {
            let limit = if i < 3 { f32::MAX } else { JPH_PI };
            if self.limit_min[i] >= self.limit_max[i] {
                self.fixed_axes |= 1 << i;
            } else if self.limit_min[i] <= -limit && self.limit_max[i] >= limit {
                self.free_axes |= 1 << i;
            }
        }
        if old != (self.free_axes, self.fixed_axes) {
            self.reset_warm_start();
        }
    }

    fn is_motor_active(&self, axis: usize) -> bool {
        self.motor_state[axis] != EMotorState::Off || self.has_friction(axis)
    }

    fn cache_translation_motor_active(&mut self) {
        self.translation_motor_active = (0..3).any(|i| self.is_motor_active(i));
    }

    fn cache_rotation_motor_active(&mut self) {
        self.rotation_motor_active = (3..6).any(|i| self.is_motor_active(i));
    }

    fn cache_has_spring_limits(&mut self) {
        self.has_spring_limits = self.limits_spring_settings.iter().any(|spring| spring.frequency > 0.0);
    }

    fn is_fixed(&self, axis: usize) -> bool {
        self.fixed_axes & 1 << axis != 0
    }

    fn is_free(&self, axis: usize) -> bool {
        self.free_axes & 1 << axis != 0
    }

    fn has_friction(&self, axis: usize) -> bool {
        !self.is_fixed(axis) && self.max_friction[axis] > 0.0
    }

    fn is_translation_constrained(&self) -> bool {
        self.free_axes & Self::TRANSLATION != Self::TRANSLATION
    }

    fn is_translation_fully_constrained(&self) -> bool {
        self.fixed_axes & Self::TRANSLATION == Self::TRANSLATION && !self.has_spring_limits
    }

    fn is_rotation_constrained(&self) -> bool {
        self.free_axes & Self::ROTATION != Self::ROTATION
    }

    fn is_rotation_fully_constrained(&self) -> bool {
        self.fixed_axes & Self::ROTATION == Self::ROTATION
    }

    /// How far a displacement is outside of the limits of an axis, `None` inside of them.
    fn get_limit_error(&self, axis: usize, displacement: f32) -> Option<f32> {
        let (min, max) = (self.limit_min[axis], self.limit_max[axis]);
        if self.is_fixed(axis) || (!self.is_free(axis) && displacement <= min) {
            Some(displacement - min)
        } else if !self.is_free(axis) && displacement >= max {
            Some(displacement - max)
        } else {
            None
        }
    }

    /// The bias for the velocity and the spring of a motor, or friction. `None` when it does nothing.
    fn get_motor(&self, axis: usize, target_velocity: f32) -> Option<(f32, Option<SpringSettings>)> {
        let spring = self.motor_settings[axis].spring_settings;
        match self.motor_state[axis] {
            EMotorState::Off if self.has_friction(axis) => Some((0.0, None)),
            EMotorState::Velocity => Some((-target_velocity, None)),
            EMotorState::Position if spring.has_stiffness() => Some((0.0, Some(spring))),
            EMotorState::PositionAndVelocity if spring.has_stiffness_or_damping() => {
                Some((-target_velocity, Some(spring)))
            }
            _ => None,
        }
    }

    /// The smallest and the largest impulse of a motor or of friction.
    fn get_motor_limits(&self, axis: usize, delta_time: f32) -> (f32, f32) {
        let settings = &self.motor_settings[axis];
        if self.motor_state[axis] == EMotorState::Off {
            let max = self.max_friction[axis] * delta_time;
            (-max, max)
        } else if axis < 3 {
            (delta_time * settings.min_force_limit, delta_time * settings.max_force_limit)
        } else {
            (delta_time * settings.min_torque_limit, delta_time * settings.max_torque_limit)
        }
    }

    /// `r1 + u`, `r2` and `u`: the point of body 2 relative to both centers of mass and to the point of body 1.
    fn get_position_constraint_properties(&self, body1: BodyRef, body2: BodyRef) -> [Vec3; 3] {
        let p1 = body1.get_center_of_mass_transform() * self.local_space_position1;
        let p2 = body2.get_center_of_mass_transform() * self.local_space_position2;
        [body1.get_center_of_mass_position(), body2.get_center_of_mass_position(), p1].map(|p| Vec3::from(p2 - p))
    }

    /// The angles between the rotation `q` and the target of the motors around the axes of the constraint of body 2.
    fn get_rotation_error(&self, q: Quat) -> Vec3 {
        // R2 is the rotation of body 2 with the target: R2 * constraint_to_body2 = body1_to_world * target. With
        // R2 = body2_to_world * diff * constraint_to_body2^* this gives target = q * diff.
        let target = self.target_orientation;
        let target = if q.dot(target) > 0.0 { target } else { -target }; // The shortest path
        let diff = q.conjugated() * target;
        // Only the rotation around the axes with a position motor. q = swing * twist <=> swing = q * twist^*
        let without = |axis| diff * diff.get_twist(axis).conjugated();
        let diff = match [3, 4, 5].map(|i| self.motor_state[i].is_position_motor()) {
            [true, false, false] => diff.get_twist(Vec3::axis_x()),
            [false, true, false] => diff.get_twist(Vec3::axis_y()),
            [false, false, true] => diff.get_twist(Vec3::axis_z()),
            [true, true, false] => without(Vec3::axis_z()),
            [true, false, true] => without(Vec3::axis_y()),
            [false, true, true] => without(Vec3::axis_x()),
            _ => diff,
        };
        // For a small angle, sin(x) = x; for a large one the sign is right
        -2.0 * diff.get_xyz()
    }

    /// Sets the limits of the translation, see [`SixDOFConstraintSettings::limit_min`].
    pub fn set_translation_limits(&mut self, limit_min: Vec3, limit_max: Vec3) {
        for i in 0..3 {
            (self.limit_min[i], self.limit_max[i]) = (limit_min[i], limit_max[i]);
        }
        self.update_translation_limits();
        self.update_fixed_free_axes();
    }

    /// Sets the limits of the rotation, see [`SixDOFConstraintSettings::limit_min`].
    pub fn set_rotation_limits(&mut self, limit_min: Vec3, limit_max: Vec3) {
        for i in 0..3 {
            (self.limit_min[i + 3], self.limit_max[i + 3]) = (limit_min[i], limit_max[i]);
        }
        self.update_rotation_limits();
        self.update_fixed_free_axes();
    }

    /// The minimum of an axis.
    pub fn get_limits_min(&self, axis: EAxis) -> f32 {
        self.limit_min[axis as usize]
    }

    /// The maximum of an axis.
    pub fn get_limits_max(&self, axis: EAxis) -> f32 {
        self.limit_max[axis as usize]
    }

    /// The minimums of the translation.
    pub fn get_translation_limits_min(&self) -> Vec3 {
        let [x, y, z, ..] = self.limit_min;
        Vec3::new(x, y, z)
    }

    /// The maximums of the translation.
    pub fn get_translation_limits_max(&self) -> Vec3 {
        let [x, y, z, ..] = self.limit_max;
        Vec3::new(x, y, z)
    }

    /// The minimums of the rotation.
    pub fn get_rotation_limits_min(&self) -> Vec3 {
        let [.., x, y, z] = self.limit_min;
        Vec3::new(x, y, z)
    }

    /// The maximums of the rotation.
    pub fn get_rotation_limits_max(&self) -> Vec3 {
        let [.., x, y, z] = self.limit_max;
        Vec3::new(x, y, z)
    }

    /// If an axis is fixed.
    pub fn is_fixed_axis(&self, axis: EAxis) -> bool {
        self.is_fixed(axis as usize)
    }

    /// If an axis is free.
    pub fn is_free_axis(&self, axis: EAxis) -> bool {
        self.is_free(axis as usize)
    }

    /// The spring of the limits of a translation axis. Panics for a rotation axis.
    pub fn get_limits_spring_settings(&self, axis: EAxis) -> &SpringSettings {
        &self.limits_spring_settings[axis as usize]
    }

    /// Sets the spring of the limits of a translation axis. Panics for a rotation axis.
    pub fn set_limits_spring_settings(&mut self, axis: EAxis, limits_spring_settings: SpringSettings) {
        self.limits_spring_settings[axis as usize] = limits_spring_settings;
        self.cache_has_spring_limits();
    }

    /// Sets the maximum force (unit: N) or torque (unit: N m) of the friction.
    pub fn set_max_friction(&mut self, axis: EAxis, friction: f32) {
        let axis = axis as usize;
        self.max_friction[axis] = friction;
        if axis < 3 {
            self.cache_translation_motor_active();
        } else {
            self.cache_rotation_motor_active();
        }
    }

    /// The maximum force (unit: N) or torque (unit: N m) of the friction.
    pub fn get_max_friction(&self, axis: EAxis) -> f32 {
        self.max_friction[axis as usize]
    }

    /// The present rotation `q` of the constraint: `R2 * constraint_to_body2 = R1 * constraint_to_body1 * q`. See
    /// [`PhysicsSystem::with_constraint_and_bodies`].
    pub fn get_rotation_in_constraint_space(&self, body1: BodyRef, body2: BodyRef) -> Quat {
        debug_assert!(body1.get_id() == self.body1 && body2.get_id() == self.body2);
        (body1.get_rotation() * self.constraint_to_body1).conjugated() * body2.get_rotation() * self.constraint_to_body2
    }

    /// The settings of a motor.
    pub fn get_motor_settings(&self, axis: EAxis) -> &MotorSettings {
        &self.motor_settings[axis as usize]
    }

    /// The settings of a motor, to change them.
    pub fn get_motor_settings_mut(&mut self, axis: EAxis) -> &mut MotorSettings {
        &mut self.motor_settings[axis as usize]
    }

    /// Turns a motor on or off. Its settings must be valid.
    pub fn set_motor_state(&mut self, axis: EAxis, state: EMotorState) {
        let axis = axis as usize;
        debug_assert!(state == EMotorState::Off || self.motor_settings[axis].is_valid());
        if self.motor_state[axis] != state {
            self.motor_state[axis] = state;
            // No warm start with the impulse of another mode
            if axis < 3 {
                self.motor_translation_parts[axis].deactivate();
                self.cache_translation_motor_active();
            } else {
                self.motor_rotation_parts[axis - 3].deactivate();
                self.cache_rotation_motor_active();
            }
        }
    }

    /// What a motor does.
    pub fn get_motor_state(&self, axis: EAxis) -> EMotorState {
        self.motor_state[axis as usize]
    }

    /// Sets the target velocity in the space of the constraint of body 1.
    pub fn set_target_velocity_cs(&mut self, velocity: Vec3) {
        self.target_velocity = velocity;
    }

    /// The target velocity in the space of the constraint of body 1.
    pub fn get_target_velocity_cs(&self) -> Vec3 {
        self.target_velocity
    }

    /// Sets the target angular velocity in the space of the constraint of body 2.
    pub fn set_target_angular_velocity_cs(&mut self, angular_velocity: Vec3) {
        self.target_angular_velocity = angular_velocity;
    }

    /// The target angular velocity in the space of the constraint of body 2.
    pub fn get_target_angular_velocity_cs(&self) -> Vec3 {
        self.target_angular_velocity
    }

    /// Sets the target position in the space of the constraint of body 1.
    pub fn set_target_position_cs(&mut self, position: Vec3) {
        self.target_position = position;
    }

    /// The target position in the space of the constraint of body 1.
    pub fn get_target_position_cs(&self) -> Vec3 {
        self.target_position
    }

    /// Sets the target rotation in the space of the constraint, clamped to the limits.
    pub fn set_target_orientation_cs(&mut self, orientation: Quat) {
        let (mut q_swing, mut q_twist) = orientation.get_swing_twist();
        let clamped = self.swing_twist_part.clamp_swing_twist(&mut q_swing, &mut q_twist);
        self.target_orientation = if clamped != 0 { q_swing * q_twist } else { orientation };
    }

    /// The target rotation in the space of the constraint.
    pub fn get_target_orientation_cs(&self) -> Quat {
        self.target_orientation
    }

    /// Sets the target rotation from that of body 2 relative to body 1.
    pub fn set_target_orientation_bs(&mut self, orientation: Quat) {
        self.set_target_orientation_cs(self.constraint_to_body1.conjugated() * orientation * self.constraint_to_body2);
    }

    /// The linear impulse of the last step.
    pub fn get_total_lambda_position(&self) -> Vec3 {
        if self.is_translation_fully_constrained() {
            return self.point_part.get_total_lambda();
        }
        let [x, y, z] = &self.translation_parts;
        Vec3::new(x.get_total_lambda(), y.get_total_lambda(), z.get_total_lambda())
    }

    /// The angular impulse of the last step of the limits.
    pub fn get_total_lambda_rotation(&self) -> Vec3 {
        if self.is_rotation_fully_constrained() {
            return self.rotation_part.get_total_lambda();
        }
        let part = &self.swing_twist_part;
        Vec3::new(part.get_total_twist_lambda(), part.get_total_swing_y_lambda(), part.get_total_swing_z_lambda())
    }

    /// The linear impulses of the last step of the motors or friction.
    pub fn get_total_lambda_motor_translation(&self) -> Vec3 {
        let [x, y, z] = &self.motor_translation_parts;
        Vec3::new(x.get_total_lambda(), y.get_total_lambda(), z.get_total_lambda())
    }

    /// The angular impulses of the last step of the motors or friction.
    pub fn get_total_lambda_motor_rotation(&self) -> Vec3 {
        let [x, y, z] = &self.motor_rotation_parts;
        Vec3::new(x.get_total_lambda(), y.get_total_lambda(), z.get_total_lambda())
    }
}

impl Constraint for SixDOFConstraint {
    two_body_constraint!(SixDOF);

    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        if id == self.body1 {
            self.local_space_position1 -= delta_com;
        } else if id == self.body2 {
            self.local_space_position2 -= delta_com;
        }
    }

    fn reset_warm_start(&mut self) {
        self.motor_translation_parts.iter_mut().for_each(AxisConstraintPart::deactivate);
        self.motor_rotation_parts.iter_mut().for_each(AngleConstraintPart::deactivate);
        self.rotation_part.deactivate();
        self.swing_twist_part.deactivate();
        self.point_part.deactivate();
        self.translation_parts.iter_mut().for_each(AxisConstraintPart::deactivate);
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) {
        let b = &two_bodies([self.body1, self.body2], bodies);
        self.bodies = SolverBodies::new(b);
        let [rotation1, rotation2] = b.map(|body| body.get_rotation());
        let body1_to_world = rotation1 * self.constraint_to_body1;
        let axes = Mat44::rotation(body1_to_world);
        self.translation_axes = from_fn(|i| axes.get_column3(i));

        if self.is_translation_fully_constrained() {
            let (r1, r2) = (self.local_space_position1, self.local_space_position2);
            let (rotation1, rotation2) = (Mat44::rotation(rotation1), Mat44::rotation(rotation2));
            self.point_part.calculate_constraint_properties(b, rotation1, r1, rotation2, r2);
        } else if self.is_translation_constrained() || self.translation_motor_active {
            let [r1_plus_u, r2, u] = self.get_position_constraint_properties(*b[0], *b[1]);
            for i in 0..3 {
                let axis = self.translation_axes[i];
                let displacement = axis.dot(u);
                self.displacement[i] = displacement;

                let error = self.get_limit_error(i, displacement);
                let (part, spring) = (&mut self.translation_parts[i], &self.limits_spring_settings[i]);
                match error {
                    Some(c) => part.calculate_constraint_properties_with_settings_for_limit(
                        delta_time, b, r1_plus_u, r2, axis, 0.0, c, spring,
                    ),
                    None => part.deactivate(),
                }

                let motor = self.get_motor(i, self.target_velocity[i]);
                let part = &mut self.motor_translation_parts[i];
                match motor {
                    Some((bias, None)) => part.calculate_constraint_properties(b, r1_plus_u, r2, axis, bias),
                    Some((bias, Some(spring))) => {
                        let c = displacement - self.target_position[i];
                        part.calculate_constraint_properties_with_settings_for_motor(
                            delta_time, b, r1_plus_u, r2, axis, bias, c, &spring,
                        );
                    }
                    None => part.deactivate(),
                }
            }
        }

        if self.is_rotation_fully_constrained() {
            let (rotation1, rotation2) = (Mat44::rotation(rotation1), Mat44::rotation(rotation2));
            self.rotation_part.calculate_constraint_properties(b, rotation1, rotation2);
        } else if self.is_rotation_constrained() || self.rotation_motor_active {
            let body2_to_world = rotation2 * self.constraint_to_body2;
            let q = body1_to_world.conjugated() * body2_to_world;
            if self.is_rotation_constrained() {
                self.swing_twist_part.calculate_constraint_properties(b, q, body1_to_world);
            } else {
                self.swing_twist_part.deactivate();
            }

            if self.rotation_motor_active {
                let axes = Mat44::rotation(body2_to_world);
                self.rotation_axes = from_fn(|i| axes.get_column3(i));
                let error = self.get_rotation_error(q);
                for i in 0..3 {
                    let axis = self.rotation_axes[i];
                    let motor = self.get_motor(i + 3, self.target_angular_velocity[i]);
                    let part = &mut self.motor_rotation_parts[i];
                    match motor {
                        Some((bias, None)) => part.calculate_constraint_properties(b, axis, bias),
                        Some((bias, Some(spring))) => part.calculate_constraint_properties_with_settings_for_motor(
                            delta_time, b, axis, bias, error[i], &spring,
                        ),
                        None => part.deactivate(),
                    }
                }
            }
        }
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        let v = &mut self.bodies.load(bodies);
        let ratio = warm_start_impulse_ratio;
        if self.translation_motor_active {
            for (part, axis) in self.motor_translation_parts.iter_mut().zip(self.translation_axes) {
                if part.is_active() {
                    part.warm_start(v, axis, ratio);
                }
            }
        }
        if self.rotation_motor_active {
            self.motor_rotation_parts
                .iter_mut()
                .filter(|part| part.is_active())
                .for_each(|part| part.warm_start(v, ratio));
        }
        if self.is_rotation_fully_constrained() {
            self.rotation_part.warm_start(v, ratio);
        } else if self.is_rotation_constrained() {
            self.swing_twist_part.warm_start(v, ratio);
        }
        if self.is_translation_fully_constrained() {
            self.point_part.warm_start(v, ratio);
        } else if self.is_translation_constrained() {
            for (part, axis) in self.translation_parts.iter_mut().zip(self.translation_axes) {
                if part.is_active() {
                    part.warm_start(v, axis, ratio);
                }
            }
        }
        v.store_all(bodies);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) -> bool {
        let v = &mut self.bodies.load(bodies);
        let mut impulse = false;
        if self.translation_motor_active {
            for i in 0..3 {
                if self.motor_translation_parts[i].is_active() {
                    let (min, max) = self.get_motor_limits(i, delta_time);
                    let axis = self.translation_axes[i];
                    impulse |= self.motor_translation_parts[i].solve_velocity_constraint(v, axis, min, max);
                }
            }
        }
        if self.rotation_motor_active {
            for i in 0..3 {
                if self.motor_rotation_parts[i].is_active() {
                    let (min, max) = self.get_motor_limits(i + 3, delta_time);
                    impulse |=
                        self.motor_rotation_parts[i].solve_velocity_constraint(v, self.rotation_axes[i], min, max);
                }
            }
        }
        if self.is_rotation_fully_constrained() {
            impulse |= self.rotation_part.solve_velocity_constraint(v);
        } else if self.is_rotation_constrained() {
            impulse |= self.swing_twist_part.solve_velocity_constraint(v);
        }
        if self.is_translation_fully_constrained() {
            impulse |= self.point_part.solve_velocity_constraint(v);
        } else if self.is_translation_constrained() {
            for i in 0..3 {
                if self.translation_parts[i].is_active() {
                    // A limit only pushes back
                    let (mut min, mut max) = (-f32::MAX, f32::MAX);
                    if !self.is_fixed(i) {
                        debug_assert!(!self.is_free(i));
                        if self.displacement[i] <= self.limit_min[i] {
                            min = 0.0;
                        } else if self.displacement[i] >= self.limit_max[i] {
                            max = 0.0;
                        }
                    }
                    let axis = self.translation_axes[i];
                    impulse |= self.translation_parts[i].solve_velocity_constraint(v, axis, min, max);
                }
            }
        }
        v.store_all(bodies);
        impulse
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, _: f32, baumgarte: f32) -> bool {
        let b = &two_bodies([self.body1, self.body2], bodies);
        let (c1, c2) = (self.constraint_to_body1, self.constraint_to_body2);
        let rotations = || b.map(|body| Mat44::rotation(body.get_rotation()));
        let mut applied = false;
        if self.is_rotation_fully_constrained() {
            // The rotation of the constraint is the one at the limits. With q2 = q1 r0 and q2 c2 = q1 c1 q, r0^* = c2 (c1 q)^*.
            let inv_initial_orientation = c2 * (c1 * Quat::euler_angles(self.get_rotation_limits_min())).conjugated();
            let [rotation1, rotation2] = rotations();
            self.rotation_part.calculate_constraint_properties(b, rotation1, rotation2);
            applied |= self.rotation_part.solve_position_constraint(b, inv_initial_orientation, baumgarte);
        } else if self.is_rotation_constrained() {
            let q = self.get_rotation_in_constraint_space(*b[0], *b[1]);
            applied |= self.swing_twist_part.solve_position_constraint(b, q, c1, c2, baumgarte);
        }

        if self.is_translation_fully_constrained() {
            let r1 = self.local_space_position1 + c1 * self.get_translation_limits_min();
            let [rotation1, rotation2] = rotations();
            self.point_part.calculate_constraint_properties(b, rotation1, r1, rotation2, self.local_space_position2);
            applied |= self.point_part.solve_position_constraint(b, baumgarte);
        } else if self.is_translation_constrained() {
            for (i, rotate_axis) in
                [Quat::rotate_axis_x, Quat::rotate_axis_y, Quat::rotate_axis_z].into_iter().enumerate()
            {
                // The bias corrects a soft limit
                if self.limits_spring_settings[i].frequency <= 0.0 {
                    // The axis before moved the bodies
                    let [r1_plus_u, r2, u] = self.get_position_constraint_properties(*b[0], *b[1]);
                    let axis = rotate_axis(b[0].get_rotation() * c1);
                    let error = self.get_limit_error(i, u.dot(axis)).unwrap_or(0.0);
                    if error != 0.0 {
                        let part = &mut self.translation_parts[i];
                        part.calculate_constraint_properties(b, r1_plus_u, r2, axis, 0.0);
                        applied |= part.solve_position_constraint(b, axis, error, baumgarte);
                    }
                }
            }
        }
        applied
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.translation_parts.iter().try_for_each(|part| part.save_state(stream))?;
        self.point_part.save_state(stream)?;
        self.swing_twist_part.save_state(stream)?;
        self.rotation_part.save_state(stream)?;
        self.motor_translation_parts.iter().try_for_each(|part| part.save_state(stream))?;
        self.motor_rotation_parts.iter().try_for_each(|part| part.save_state(stream))?;
        self.motor_state.save_binary_state(stream)?;
        self.target_velocity.save_binary_state(stream)?;
        self.target_angular_velocity.save_binary_state(stream)?;
        self.target_position.save_binary_state(stream)?;
        self.target_orientation.save_binary_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        let stream = &mut StreamIn::without_factory(stream);
        self.translation_parts.iter_mut().try_for_each(|part| part.restore_state(stream))?;
        self.point_part.restore_state(stream)?;
        self.swing_twist_part.restore_state(stream)?;
        self.rotation_part.restore_state(stream)?;
        self.motor_translation_parts.iter_mut().try_for_each(|part| part.restore_state(stream))?;
        self.motor_rotation_parts.iter_mut().try_for_each(|part| part.restore_state(stream))?;
        self.motor_state.restore_binary_state(stream)?;
        self.target_velocity.restore_binary_state(stream)?;
        self.target_angular_velocity.restore_binary_state(stream)?;
        self.target_position.restore_binary_state(stream)?;
        self.target_orientation.restore_binary_state(stream)?;
        self.cache_translation_motor_active();
        self.cache_rotation_motor_active();
        Ok(())
    }

    /// As in C++, the settings do not have the springs of the limits.
    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        Some(Arc::new(SixDOFConstraintSettings {
            base: TwoBodyConstraintSettingsBase { base: self.base.to_constraint_settings() },
            space: EConstraintSpace::LocalToBodyCOM,
            position1: self.local_space_position1.into(),
            axis_x1: self.constraint_to_body1.rotate_axis_x(),
            axis_y1: self.constraint_to_body1.rotate_axis_y(),
            position2: self.local_space_position2.into(),
            axis_x2: self.constraint_to_body2.rotate_axis_x(),
            axis_y2: self.constraint_to_body2.rotate_axis_y(),
            max_friction: self.max_friction,
            swing_type: self.swing_twist_part.get_swing_type(),
            limit_min: self.limit_min,
            limit_max: self.limit_max,
            limits_spring_settings: Default::default(),
            motor_settings: self.motor_settings,
        }))
    }
}

impl TwoBodyConstraint for SixDOFConstraint {
    fn get_body1(&self) -> BodyID {
        self.body1
    }

    fn get_body2(&self) -> BodyID {
        self.body2
    }

    fn get_constraint_to_body1_matrix(&self) -> Mat44 {
        Mat44::rotation_translation(self.constraint_to_body1, self.local_space_position1)
    }

    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        Mat44::rotation_translation(self.constraint_to_body2, self.local_space_position2)
    }
}
