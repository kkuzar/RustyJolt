// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, Quat, Vec3, Vec4};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result;
use std::sync::Arc;

/// Holds two bodies together at one point and limits the swing and the twist. It is for the joints of humans.
///
/// The saved state has the motors and their targets, but not the limits, the friction and the settings of the motors.
///
/// The swing motor and the friction need a rotation around both swing axes or around none. If
/// [`BodyCreationSettings::allowed_dofs`] of the bodies leave only one, such as with `PLANE_2D`, a debug build panics in the
/// step, as an assertion of C++ does.
#[derive(Clone)]
pub struct SwingTwistConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
    local_space_position1: Vec3,
    local_space_position2: Vec3,
    constraint_to_body1: Quat,
    constraint_to_body2: Quat,
    normal_half_cone_angle: f32,
    plane_half_cone_angle: f32,
    twist_min_angle: f32,
    twist_max_angle: f32,
    max_friction_torque: f32,
    swing_motor_settings: MotorSettings,
    twist_motor_settings: MotorSettings,
    swing_motor_state: EMotorState,
    twist_motor_state: EMotorState,
    target_angular_velocity: Vec3,
    target_orientation: Quat,
    /// The axes of the motors in world space: twist, then swing around Y and Z.
    motor_axes: [Vec3; 3],
    point_part: PointConstraintPart,
    swing_twist_part: SwingTwistConstraintPart,
    /// The motors or the friction.
    motor_parts: [AngleConstraintPart; 3],
}

impl SwingTwistConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &SwingTwistConstraintSettings) -> Self {
        let constraint_to_body = |twist_axis: Vec3, plane_axis: Vec3| {
            let columns = [twist_axis, plane_axis.cross(twist_axis), plane_axis].map(|axis| Vec4::from_vec3(axis, 0.0));
            Mat44::new(columns[0], columns[1], columns[2], Vec4::new(0.0, 0.0, 0.0, 1.0)).get_quaternion()
        };
        let mut constraint_to_body1 = constraint_to_body(settings.twist_axis1, settings.plane_axis1);
        let mut constraint_to_body2 = constraint_to_body(settings.twist_axis2, settings.plane_axis2);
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
            normal_half_cone_angle: settings.normal_half_cone_angle,
            plane_half_cone_angle: settings.plane_half_cone_angle,
            twist_min_angle: settings.twist_min_angle,
            twist_max_angle: settings.twist_max_angle,
            max_friction_torque: settings.max_friction_torque,
            swing_motor_settings: settings.swing_motor_settings,
            twist_motor_settings: settings.twist_motor_settings,
            swing_motor_state: EMotorState::Off,
            twist_motor_state: EMotorState::Off,
            target_angular_velocity: Vec3::zero(),
            target_orientation: Quat::identity(),
            motor_axes: Default::default(),
            point_part: Default::default(),
            swing_twist_part: Default::default(),
            motor_parts: Default::default(),
        };
        constraint.swing_twist_part.set_swing_type(settings.swing_type);
        constraint.update_limits();
        constraint
    }

    fn update_limits(&mut self) {
        self.swing_twist_part.set_limits(
            self.twist_min_angle,
            self.twist_max_angle,
            -self.plane_half_cone_angle,
            self.plane_half_cone_angle,
            -self.normal_half_cone_angle,
            self.normal_half_cone_angle,
        );
    }

    /// From the space of the constraint of each body to world space.
    #[inline(always)]
    fn constraint_to_world(&self, body1: BodyRef, body2: BodyRef) -> [Quat; 2] {
        [body1.get_rotation() * self.constraint_to_body1, body2.get_rotation() * self.constraint_to_body2]
    }

    /// The position on body 1 relative to its center of mass.
    pub fn get_local_space_position1(&self) -> Vec3 {
        self.local_space_position1
    }

    /// The position on body 2 relative to its center of mass.
    pub fn get_local_space_position2(&self) -> Vec3 {
        self.local_space_position2
    }

    /// From the space of the constraint to that of body 1.
    pub fn get_constraint_to_body1(&self) -> Quat {
        self.constraint_to_body1
    }

    /// From the space of the constraint to that of body 2.
    pub fn get_constraint_to_body2(&self) -> Quat {
        self.constraint_to_body2
    }

    /// The limit of the swing around the normal axis (unit: rad).
    pub fn get_normal_half_cone_angle(&self) -> f32 {
        self.normal_half_cone_angle
    }

    /// Sets the limit of the swing around the normal axis (unit: rad).
    pub fn set_normal_half_cone_angle(&mut self, angle: f32) {
        self.normal_half_cone_angle = angle;
        self.update_limits();
    }

    /// The limit of the swing around the plane axis (unit: rad).
    pub fn get_plane_half_cone_angle(&self) -> f32 {
        self.plane_half_cone_angle
    }

    /// Sets the limit of the swing around the plane axis (unit: rad).
    pub fn set_plane_half_cone_angle(&mut self, angle: f32) {
        self.plane_half_cone_angle = angle;
        self.update_limits();
    }

    /// The minimum twist (unit: rad).
    pub fn get_twist_min_angle(&self) -> f32 {
        self.twist_min_angle
    }

    /// Sets the minimum twist (unit: rad).
    pub fn set_twist_min_angle(&mut self, angle: f32) {
        self.twist_min_angle = angle;
        self.update_limits();
    }

    /// The maximum twist (unit: rad).
    pub fn get_twist_max_angle(&self) -> f32 {
        self.twist_max_angle
    }

    /// Sets the maximum twist (unit: rad).
    pub fn set_twist_max_angle(&mut self, angle: f32) {
        self.twist_max_angle = angle;
        self.update_limits();
    }

    /// The settings of the motor of the swing.
    pub fn get_swing_motor_settings(&self) -> &MotorSettings {
        &self.swing_motor_settings
    }

    /// The settings of the motor of the swing, to change them.
    pub fn get_swing_motor_settings_mut(&mut self) -> &mut MotorSettings {
        &mut self.swing_motor_settings
    }

    /// The settings of the motor of the twist.
    pub fn get_twist_motor_settings(&self) -> &MotorSettings {
        &self.twist_motor_settings
    }

    /// The settings of the motor of the twist, to change them.
    pub fn get_twist_motor_settings_mut(&mut self) -> &mut MotorSettings {
        &mut self.twist_motor_settings
    }

    /// Sets the maximum torque of the friction (unit: N m).
    pub fn set_max_friction_torque(&mut self, friction_torque: f32) {
        self.max_friction_torque = friction_torque;
    }

    /// The maximum torque of the friction (unit: N m).
    pub fn get_max_friction_torque(&self) -> f32 {
        self.max_friction_torque
    }

    /// Turns the motor of the swing on or off. Its settings must be valid.
    pub fn set_swing_motor_state(&mut self, state: EMotorState) {
        debug_assert!(state == EMotorState::Off || self.swing_motor_settings.is_valid());
        if self.swing_motor_state != state {
            self.swing_motor_state = state;
            // No warm start with the impulse of another mode. C++ forgets that of the twist too
            self.motor_parts.iter_mut().for_each(AngleConstraintPart::deactivate);
        }
    }

    /// What the motor of the swing does.
    pub fn get_swing_motor_state(&self) -> EMotorState {
        self.swing_motor_state
    }

    /// Turns the motor of the twist on or off. Its settings must be valid.
    pub fn set_twist_motor_state(&mut self, state: EMotorState) {
        debug_assert!(state == EMotorState::Off || self.twist_motor_settings.is_valid());
        if self.twist_motor_state != state {
            self.twist_motor_state = state;
            self.motor_parts[0].deactivate();
        }
    }

    /// What the motor of the twist does.
    pub fn get_twist_motor_state(&self) -> EMotorState {
        self.twist_motor_state
    }

    /// Sets the target angular velocity of body 2 in the space of the constraint of body 2.
    pub fn set_target_angular_velocity_cs(&mut self, angular_velocity: Vec3) {
        self.target_angular_velocity = angular_velocity;
    }

    /// The target angular velocity of body 2 in the space of the constraint of body 2.
    pub fn get_target_angular_velocity_cs(&self) -> Vec3 {
        self.target_angular_velocity
    }

    /// Sets the target angular velocity of body 2 in the space of body 2.
    pub fn set_target_angular_velocity_bs(&mut self, angular_velocity: Vec3) {
        self.target_angular_velocity = self.constraint_to_body2.inverse_rotate(angular_velocity);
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

    /// The present rotation `q` of the constraint: `R2 * constraint_to_body2 = R1 * constraint_to_body1 * q`. See
    /// [`PhysicsSystem::with_constraint_and_bodies`].
    pub fn get_rotation_in_constraint_space(&self, body1: BodyRef, body2: BodyRef) -> Quat {
        debug_assert!(body1.get_id() == self.body1 && body2.get_id() == self.body2);
        let [body1_to_world, body2_to_world] = self.constraint_to_world(body1, body2);
        body1_to_world.conjugated() * body2_to_world
    }

    /// The linear impulse of the last step.
    pub fn get_total_lambda_position(&self) -> Vec3 {
        self.point_part.get_total_lambda()
    }

    /// The angular impulse of the last step of the twist.
    pub fn get_total_lambda_twist(&self) -> f32 {
        self.swing_twist_part.get_total_twist_lambda()
    }

    /// The angular impulse of the last step of the swing around Y.
    pub fn get_total_lambda_swing_y(&self) -> f32 {
        self.swing_twist_part.get_total_swing_y_lambda()
    }

    /// The angular impulse of the last step of the swing around Z.
    pub fn get_total_lambda_swing_z(&self) -> f32 {
        self.swing_twist_part.get_total_swing_z_lambda()
    }

    /// The angular impulses of the last step of the motors or friction.
    pub fn get_total_lambda_motor(&self) -> Vec3 {
        let [twist, swing_y, swing_z] = &self.motor_parts;
        Vec3::new(twist.get_total_lambda(), swing_y.get_total_lambda(), swing_z.get_total_lambda())
    }
}

impl Constraint for SwingTwistConstraint {
    two_body_constraint!(SwingTwist);

    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        if id == self.body1 {
            self.local_space_position1 -= delta_com;
        } else if id == self.body2 {
            self.local_space_position2 -= delta_com;
        }
    }

    fn reset_warm_start(&mut self) {
        self.motor_parts.iter_mut().for_each(AngleConstraintPart::deactivate);
        self.swing_twist_part.deactivate();
        self.point_part.deactivate();
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) {
        let b = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        let [rotation1, rotation2] = b.map(|body| Mat44::rotation(body.get_rotation()));
        let (r1, r2) = (self.local_space_position1, self.local_space_position2);
        self.point_part.calculate_constraint_properties(b, rotation1, r1, rotation2, r2);

        let [body1_to_world, body2_to_world] = self.constraint_to_world(*b[0], *b[1]);
        let q = body1_to_world.conjugated() * body2_to_world;
        self.swing_twist_part.calculate_constraint_properties(b, q, body1_to_world);

        let (swing, twist) = (self.swing_motor_state, self.twist_motor_state);
        let has_friction = self.max_friction_torque > 0.0;
        if swing == EMotorState::Off && !has_friction {
            // C++ does this too when the twist has a motor, so that motor has no warm start
            self.motor_parts.iter_mut().for_each(AngleConstraintPart::deactivate);
            if twist == EMotorState::Off {
                return;
            }
        }

        let axes = Mat44::rotation(body2_to_world);
        self.motor_axes = [0, 1, 2].map(|i| axes.get_column3(i));
        let mut rotation_error = Vec3::zero();
        if swing.is_position_motor() || twist.is_position_motor() {
            // R2 is the rotation of body 2 with the target: R2 * constraint_to_body2 = body1_to_world * target. With
            // R2 = body2_to_world * diff * constraint_to_body2^* this gives target = q * diff. For a small angle, sin(x) = x;
            // for a large one the sign is right.
            let target = self.target_orientation;
            let target = if q.dot(target) > 0.0 { target } else { -target }; // The shortest path
            rotation_error = -2.0 * (q.conjugated() * target).get_xyz();
        }
        for (i, part) in self.motor_parts.iter_mut().enumerate() {
            let (state, settings) =
                if i == 0 { (twist, &self.twist_motor_settings) } else { (swing, &self.swing_motor_settings) };
            let (axis, spring) = (self.motor_axes[i], &settings.spring_settings);
            let velocity_bias = -self.target_angular_velocity[i];
            let mut position_motor = |bias| {
                let c = rotation_error[i];
                part.calculate_constraint_properties_with_settings_for_motor(delta_time, b, axis, bias, c, spring);
            };
            match state {
                EMotorState::Off if has_friction => part.calculate_constraint_properties(b, axis, 0.0),
                EMotorState::Velocity => part.calculate_constraint_properties(b, axis, velocity_bias),
                EMotorState::Position if spring.has_stiffness() => position_motor(0.0),
                EMotorState::PositionAndVelocity if spring.has_stiffness_or_damping() => position_motor(velocity_bias),
                _ => part.deactivate(),
            }
        }
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        let b = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        let v = &mut VelocityPair::load(b);
        self.motor_parts.iter_mut().for_each(|part| part.warm_start(v, warm_start_impulse_ratio));
        self.swing_twist_part.warm_start(v, warm_start_impulse_ratio);
        self.point_part.warm_start(v, warm_start_impulse_ratio);
        v.store(b);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) -> bool {
        let b = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        let v = &mut VelocityPair::load(b);
        let mut impulse = false;

        let limits = |state, settings: &MotorSettings| {
            if state == EMotorState::Off {
                let max = delta_time * self.max_friction_torque;
                (-max, max)
            } else {
                (delta_time * settings.min_torque_limit, delta_time * settings.max_torque_limit)
            }
        };
        let [twist, swing_y, swing_z] = &mut self.motor_parts;
        if twist.is_active() {
            let (min, max) = limits(self.twist_motor_state, &self.twist_motor_settings);
            impulse |= twist.solve_velocity_constraint(v, self.motor_axes[0], min, max);
        }
        debug_assert_eq!(swing_y.is_active(), swing_z.is_active());
        if swing_y.is_active() {
            let (min, max) = limits(self.swing_motor_state, &self.swing_motor_settings);
            impulse |= swing_y.solve_velocity_constraint(v, self.motor_axes[1], min, max);
            impulse |= swing_z.solve_velocity_constraint(v, self.motor_axes[2], min, max);
        }

        impulse |= self.swing_twist_part.solve_velocity_constraint(v);
        impulse |= self.point_part.solve_velocity_constraint(v);
        v.store(b);
        impulse
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, _: f32, baumgarte: f32) -> bool {
        let b = &(self as &dyn TwoBodyConstraint).bodies(bodies);
        let q = self.get_rotation_in_constraint_space(*b[0], *b[1]);
        let (c1, c2) = (self.constraint_to_body1, self.constraint_to_body2);
        let rotated = self.swing_twist_part.solve_position_constraint(b, q, c1, c2, baumgarte);

        let [rotation1, rotation2] = b.map(|body| Mat44::rotation(body.get_rotation()));
        let (r1, r2) = (self.local_space_position1, self.local_space_position2);
        self.point_part.calculate_constraint_properties(b, rotation1, r1, rotation2, r2);
        self.point_part.solve_position_constraint(b, baumgarte) | rotated
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.point_part.save_state(stream)?;
        self.swing_twist_part.save_state(stream)?;
        self.motor_parts.iter().try_for_each(|part| part.save_state(stream))?;
        self.swing_motor_state.save_binary_state(stream)?;
        self.twist_motor_state.save_binary_state(stream)?;
        self.target_angular_velocity.save_binary_state(stream)?;
        self.target_orientation.save_binary_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        let stream = &mut StreamIn::without_factory(stream);
        self.point_part.restore_state(stream)?;
        self.swing_twist_part.restore_state(stream)?;
        self.motor_parts.iter_mut().try_for_each(|part| part.restore_state(stream))?;
        self.swing_motor_state.restore_binary_state(stream)?;
        self.twist_motor_state.restore_binary_state(stream)?;
        self.target_angular_velocity.restore_binary_state(stream)?;
        self.target_orientation.restore_binary_state(stream)
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        Some(Arc::new(SwingTwistConstraintSettings {
            base: TwoBodyConstraintSettingsBase { base: self.base.to_constraint_settings() },
            space: EConstraintSpace::LocalToBodyCOM,
            position1: self.local_space_position1.into(),
            twist_axis1: self.constraint_to_body1.rotate_axis_x(),
            plane_axis1: self.constraint_to_body1.rotate_axis_z(),
            position2: self.local_space_position2.into(),
            twist_axis2: self.constraint_to_body2.rotate_axis_x(),
            plane_axis2: self.constraint_to_body2.rotate_axis_z(),
            swing_type: self.swing_twist_part.get_swing_type(),
            normal_half_cone_angle: self.normal_half_cone_angle,
            plane_half_cone_angle: self.plane_half_cone_angle,
            twist_min_angle: self.twist_min_angle,
            twist_max_angle: self.twist_max_angle,
            max_friction_torque: self.max_friction_torque,
            swing_motor_settings: self.swing_motor_settings,
            twist_motor_settings: self.twist_motor_settings,
        }))
    }
}

impl TwoBodyConstraint for SwingTwistConstraint {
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
