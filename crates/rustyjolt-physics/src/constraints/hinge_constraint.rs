// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{JPH_PI, Mat44, Quat, Vec3, Vec4, Vector, center_angle_around_zero, clamp};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result;
use std::sync::Arc;

/// What [`HingeConstraint::get_current_angle`] needs, without the constraint. It never changes.
#[derive(Clone, Copy, Debug)]
pub struct HingeReference {
    /// Body 1 of the hinge.
    pub body1: BodyID,
    /// Body 2 of the hinge.
    pub body2: BodyID,
    /// The inverse of the rotation from body 1 to body 2 at the angle 0.
    pub inv_initial_orientation: Quat,
    /// The hinge axis relative to body 1.
    pub local_space_hinge_axis1: Vec3,
}

impl HingeReference {
    /// The hinge axis in world space and the rotation of body 2 relative to body 1 around it.
    #[inline]
    fn get_axis_and_angle(&self, body1: BodyRef, body2: BodyRef) -> (Vec3, f32) {
        debug_assert!(body1.get_id() == self.body1 && body2.get_id() == self.body2);
        // With r0 the rotation at the angle 0: q2 = diff q1 r0
        let rotation1 = body1.get_rotation();
        let diff = body2.get_rotation() * self.inv_initial_orientation * rotation1.conjugated();
        let a1 = rotation1 * self.local_space_hinge_axis1;
        (a1, diff.get_rotation_angle(a1))
    }

    /// See [`HingeConstraint::get_current_angle`].
    pub fn get_current_angle(&self, body1: BodyRef, body2: BodyRef) -> f32 {
        self.get_axis_and_angle(body1, body2).1
    }
}

/// Removes all degrees of freedom but the rotation around one axis.
#[derive(Clone)]
pub struct HingeConstraint {
    base: ConstraintBase,
    reference: HingeReference,
    local_space_position1: Vec3,
    local_space_position2: Vec3,
    local_space_hinge_axis2: Vec3,
    local_space_normal_axis1: Vec3,
    local_space_normal_axis2: Vec3,
    has_limits: bool,
    limits_min: f32,
    limits_max: f32,
    limits_spring_settings: SpringSettings,
    max_friction_torque: f32,
    motor_settings: MotorSettings,
    motor_state: EMotorState,
    target_angular_velocity: f32,
    target_angle: f32,
    /// The current angle.
    theta: f32,
    /// The hinge axis of body 1 in world space.
    a1: Vec3,
    point_constraint_part: PointConstraintPart,
    rotation_constraint_part: HingeRotationConstraintPart,
    rotation_limits_constraint_part: AngleConstraintPart,
    motor_constraint_part: AngleConstraintPart,
    /// Set at the start of each step.
    bodies: SolverBodies,
}

fn constraint_to_body(hinge_axis: Vec3, normal_axis: Vec3, position: Vec3) -> Mat44 {
    let [x, y, z] = [hinge_axis, normal_axis, hinge_axis.cross(normal_axis)].map(|v| Vec4::from_vec3(v, 0.0));
    Mat44::with_translation(x, y, z, position)
}

impl HingeConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &HingeConstraintSettings) -> Self {
        let limits_spring_settings = settings.limits_spring_settings;
        debug_assert!(
            settings.limits_min != settings.limits_max || limits_spring_settings.frequency > 0.0,
            "better use a fixed constraint"
        );
        let mut inv_initial_orientation = RotationEulerConstraintPart::get_inv_initial_orientation_xz(
            settings.normal_axis1,
            settings.hinge_axis1,
            settings.normal_axis2,
            settings.hinge_axis2,
        );
        let mut frames = [
            (settings.point1, settings.hinge_axis1, settings.normal_axis1),
            (settings.point2, settings.hinge_axis2, settings.normal_axis2),
        ];
        if settings.space == EConstraintSpace::WorldSpace {
            for (body, (point, hinge_axis, normal_axis)) in [body1, body2].into_iter().zip(&mut frames) {
                let inv_transform = body.get_inverse_center_of_mass_transform();
                *point = inv_transform * *point;
                *hinge_axis = inv_transform.multiply_3x3(*hinge_axis).normalized();
                *normal_axis = inv_transform.multiply_3x3(*normal_axis).normalized();
            }
            // The orientation was that of the axes in world space
            inv_initial_orientation =
                body2.get_rotation().conjugated() * inv_initial_orientation * body1.get_rotation();
        }
        let [(point1, hinge_axis1, normal_axis1), (point2, hinge_axis2, normal_axis2)] = frames;
        let mut constraint = Self {
            base: ConstraintBase::new(&settings.base.base),
            reference: HingeReference {
                body1: body1.get_id(),
                body2: body2.get_id(),
                inv_initial_orientation,
                local_space_hinge_axis1: hinge_axis1,
            },
            local_space_position1: point1.into(),
            local_space_position2: point2.into(),
            local_space_hinge_axis2: hinge_axis2,
            local_space_normal_axis1: normal_axis1,
            local_space_normal_axis2: normal_axis2,
            has_limits: false,
            limits_min: 0.0,
            limits_max: 0.0,
            limits_spring_settings,
            max_friction_torque: settings.max_friction_torque,
            motor_settings: settings.motor_settings,
            motor_state: EMotorState::Off,
            target_angular_velocity: 0.0,
            target_angle: 0.0,
            theta: 0.0,
            a1: Vec3::zero(),
            point_constraint_part: PointConstraintPart::default(),
            rotation_constraint_part: HingeRotationConstraintPart::default(),
            rotation_limits_constraint_part: AngleConstraintPart::default(),
            motor_constraint_part: AngleConstraintPart::default(),
            bodies: SolverBodies::default(),
        };
        constraint.set_limits(settings.limits_min, settings.limits_max);
        constraint
    }

    /// The position on body 1 relative to its center of mass.
    pub fn get_local_space_point1(&self) -> Vec3 {
        self.local_space_position1
    }

    /// The position on body 2 relative to its center of mass.
    pub fn get_local_space_point2(&self) -> Vec3 {
        self.local_space_position2
    }

    /// The hinge axis relative to body 1.
    pub fn get_local_space_hinge_axis1(&self) -> Vec3 {
        self.reference.local_space_hinge_axis1
    }

    /// The hinge axis relative to body 2.
    pub fn get_local_space_hinge_axis2(&self) -> Vec3 {
        self.local_space_hinge_axis2
    }

    /// The normal axis relative to body 1.
    pub fn get_local_space_normal_axis1(&self) -> Vec3 {
        self.local_space_normal_axis1
    }

    /// The normal axis relative to body 2.
    pub fn get_local_space_normal_axis2(&self) -> Vec3 {
        self.local_space_normal_axis2
    }

    /// The angle from the rest position (unit: rad). See [`PhysicsSystem::with_constraint_and_bodies`].
    pub fn get_current_angle(&self, body1: BodyRef, body2: BodyRef) -> f32 {
        self.reference.get_current_angle(body1, body2)
    }

    /// For [`GearConstraint::set_constraints`] and [`RackAndPinionConstraint::set_constraints`].
    pub fn get_reference(&self) -> HingeReference {
        self.reference
    }

    /// Sets the maximum torque of the friction (unit: N m).
    pub fn set_max_friction_torque(&mut self, friction_torque: f32) {
        self.max_friction_torque = friction_torque;
    }

    /// The maximum torque of the friction (unit: N m).
    pub fn get_max_friction_torque(&self) -> f32 {
        self.max_friction_torque
    }

    /// The settings of the motor.
    pub fn get_motor_settings(&self) -> &MotorSettings {
        &self.motor_settings
    }

    /// The settings of the motor, to change them.
    pub fn get_motor_settings_mut(&mut self) -> &mut MotorSettings {
        &mut self.motor_settings
    }

    /// Turns the motor on or off. Its settings must be valid.
    pub fn set_motor_state(&mut self, state: EMotorState) {
        debug_assert!(state == EMotorState::Off || self.motor_settings.is_valid());
        self.motor_state = state;
    }

    /// What the motor does.
    pub fn get_motor_state(&self) -> EMotorState {
        self.motor_state
    }

    /// Sets the target of the motor (unit: rad/s).
    pub fn set_target_angular_velocity(&mut self, angular_velocity: f32) {
        self.target_angular_velocity = angular_velocity;
    }

    /// The target velocity of the motor (unit: rad/s).
    pub fn get_target_angular_velocity(&self) -> f32 {
        self.target_angular_velocity
    }

    /// Sets the target of the motor (unit: rad), clamped to the limits. It must be finite.
    pub fn set_target_angle(&mut self, angle: f32) {
        debug_assert!(angle.is_finite());
        self.target_angle = if self.has_limits { clamp(angle, self.limits_min, self.limits_max) } else { angle };
    }

    /// The target angle of the motor (unit: rad).
    pub fn get_target_angle(&self) -> f32 {
        self.target_angle
    }

    /// Sets the target angle from the rotation of body 2 relative to body 1. It can be wrong when the rotation is not around
    /// the hinge axis.
    pub fn set_target_orientation_bs(&mut self, orientation: Quat) {
        // With r0 the rotation at the angle 0 and rh1 the rotation around the axis: rh1 r0 = orientation
        let rh1 = orientation * self.reference.inv_initial_orientation;
        self.set_target_angle(rh1.get_rotation_angle(self.reference.local_space_hinge_axis1));
    }

    /// Sets the limits (unit: rad): the minimum from -π to 0 and the maximum from 0 to π.
    pub fn set_limits(&mut self, limits_min: f32, limits_max: f32) {
        debug_assert!((-JPH_PI..=0.0).contains(&limits_min) && (0.0..=JPH_PI).contains(&limits_max));
        (self.limits_min, self.limits_max) = (limits_min, limits_max);
        self.has_limits = limits_min > -JPH_PI || limits_max < JPH_PI;
    }

    /// The minimum angle (unit: rad).
    pub fn get_limits_min(&self) -> f32 {
        self.limits_min
    }

    /// The maximum angle (unit: rad).
    pub fn get_limits_max(&self) -> f32 {
        self.limits_max
    }

    /// If the angle is limited.
    pub fn has_limits(&self) -> bool {
        self.has_limits
    }

    /// The spring of the limits.
    pub fn get_limits_spring_settings(&self) -> &SpringSettings {
        &self.limits_spring_settings
    }

    /// The spring of the limits, to change it.
    pub fn get_limits_spring_settings_mut(&mut self) -> &mut SpringSettings {
        &mut self.limits_spring_settings
    }

    /// Sets the spring of the limits.
    pub fn set_limits_spring_settings(&mut self, limits_spring_settings: SpringSettings) {
        self.limits_spring_settings = limits_spring_settings;
    }

    /// The linear impulse of the last step.
    pub fn get_total_lambda_position(&self) -> Vec3 {
        self.point_constraint_part.get_total_lambda()
    }

    /// The angular impulses of the last step that keep the axis.
    pub fn get_total_lambda_rotation(&self) -> Vector<2> {
        self.rotation_constraint_part.get_total_lambda()
    }

    /// The angular impulse of the last step of the limits.
    pub fn get_total_lambda_rotation_limits(&self) -> f32 {
        self.rotation_limits_constraint_part.get_total_lambda()
    }

    /// The angular impulse of the last step of the motor or friction.
    pub fn get_total_lambda_motor(&self) -> f32 {
        self.motor_constraint_part.get_total_lambda()
    }

    #[inline(always)]
    fn calculate_point_properties(&mut self, bodies: &[BodyFrame; 2]) {
        self.point_constraint_part.calculate(bodies, [self.local_space_position1, self.local_space_position2]);
    }

    #[inline(always)]
    fn calculate_rotation_properties(&mut self, bodies: &[BodyFrame; 2]) {
        let axis1 = bodies[0].rotation.multiply_3x3(self.reference.local_space_hinge_axis1.into());
        let axis2 = bodies[1].rotation.multiply_3x3(self.local_space_hinge_axis2.into());
        self.rotation_constraint_part.calculate(bodies, axis1.into(), axis2.into());
    }

    #[inline]
    fn calculate_a1_and_theta(&mut self, bodies: &[BodyStep; 2]) {
        if self.has_limits || self.motor_state != EMotorState::Off || self.max_friction_torque > 0.0 {
            (self.a1, self.theta) = self.reference.get_axis_and_angle(*bodies[0], *bodies[1]);
        }
    }

    /// If the minimum is the closest limit, and the angle to the closest limit. In C++ `IsMinLimitClosest` and
    /// `GetSmallestAngleToLimit`.
    fn get_closest_limit(&self) -> (bool, f32) {
        let dist_to_min = center_angle_around_zero(self.theta - self.limits_min);
        let dist_to_max = center_angle_around_zero(self.theta - self.limits_max);
        if dist_to_min.abs() < dist_to_max.abs() { (true, dist_to_min) } else { (false, dist_to_max) }
    }

    #[inline]
    fn calculate_limits_properties(&mut self, bodies: &[BodyStep; 2], delta_time: f32) {
        if self.has_limits && (self.theta <= self.limits_min || self.theta >= self.limits_max) {
            let c = self.get_closest_limit().1;
            self.rotation_limits_constraint_part.calculate_constraint_properties_with_settings_for_limit(
                delta_time,
                bodies,
                self.a1,
                0.0,
                c,
                &self.limits_spring_settings,
            );
        } else {
            self.rotation_limits_constraint_part.deactivate();
        }
    }

    #[inline]
    fn calculate_motor_properties(&mut self, bodies: &[BodyStep; 2], delta_time: f32) {
        let part = &mut self.motor_constraint_part;
        let spring_settings = &self.motor_settings.spring_settings;
        let (is_active, bias) = match self.motor_state {
            EMotorState::Off => (self.max_friction_torque > 0.0, 0.0),
            EMotorState::Velocity => (true, -self.target_angular_velocity),
            EMotorState::Position => (spring_settings.has_stiffness(), 0.0),
            EMotorState::PositionAndVelocity => {
                (spring_settings.has_stiffness_or_damping(), -self.target_angular_velocity)
            }
        };
        if !is_active {
            part.deactivate();
        } else if self.motor_state.is_position_motor() {
            // From 2^27, 2π is too small to change the angle and the loop of C++ does not end. Below it the bits are equal.
            let c = center_angle_around_zero((self.theta - self.target_angle) % 134217728.0);
            part.calculate_constraint_properties_with_settings_for_motor(
                delta_time,
                bodies,
                self.a1,
                bias,
                c,
                spring_settings,
            );
        } else {
            part.calculate_constraint_properties(bodies, self.a1, bias);
        }
    }
}

impl Constraint for HingeConstraint {
    two_body_constraint!(Hinge);

    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        if id == self.reference.body1 && !id.is_invalid() {
            self.local_space_position1 -= delta_com;
        } else if id == self.reference.body2 && !id.is_invalid() {
            self.local_space_position2 -= delta_com;
        }
    }

    fn reset_warm_start(&mut self) {
        self.motor_constraint_part.deactivate();
        self.point_constraint_part.deactivate();
        self.rotation_constraint_part.deactivate();
        self.rotation_limits_constraint_part.deactivate();
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) {
        let bodies = &two_bodies([self.get_body1(), self.get_body2()], bodies);
        self.bodies = SolverBodies::new(bodies);
        let frames = &[BodyFrame::new(bodies[0]), BodyFrame::new(bodies[1])];
        self.calculate_point_properties(frames);
        self.calculate_rotation_properties(frames);
        self.calculate_a1_and_theta(bodies);
        self.calculate_limits_properties(bodies, delta_time);
        self.calculate_motor_properties(bodies, delta_time);
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        let velocities = &mut self.bodies.load(bodies);
        self.motor_constraint_part.warm_start(velocities, warm_start_impulse_ratio);
        self.point_constraint_part.warm_start(velocities, warm_start_impulse_ratio);
        self.rotation_constraint_part.warm_start(velocities, warm_start_impulse_ratio);
        self.rotation_limits_constraint_part.warm_start(velocities, warm_start_impulse_ratio);
        velocities.store_all(bodies);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) -> bool {
        let velocities = &mut self.bodies.load(bodies);
        let mut applied = false;
        if self.motor_constraint_part.is_active() {
            let (min_lambda, max_lambda) = if self.motor_state == EMotorState::Off {
                let max_lambda = self.max_friction_torque * delta_time;
                (-max_lambda, max_lambda)
            } else {
                let settings = &self.motor_settings;
                (delta_time * settings.min_torque_limit, delta_time * settings.max_torque_limit)
            };
            applied |=
                self.motor_constraint_part.solve_velocity_constraint(velocities, self.a1, min_lambda, max_lambda);
        }
        applied |= self.point_constraint_part.solve_velocity_constraint(velocities);
        applied |= self.rotation_constraint_part.solve_velocity_constraint(velocities);
        if self.rotation_limits_constraint_part.is_active() {
            let (min_lambda, max_lambda) = if self.limits_min == self.limits_max {
                (-f32::MAX, f32::MAX)
            } else if self.get_closest_limit().0 {
                (0.0, f32::MAX)
            } else {
                (-f32::MAX, 0.0)
            };
            let part = &mut self.rotation_limits_constraint_part;
            applied |= part.solve_velocity_constraint(velocities, self.a1, min_lambda, max_lambda);
        }
        velocities.store_all(bodies);
        applied
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, delta_time: f32, baumgarte: f32) -> bool {
        // The motor works only on the velocities
        let bodies = &two_bodies([self.get_body1(), self.get_body2()], bodies);
        let mut frames = [BodyFrame::new(bodies[0]), BodyFrame::new(bodies[1])];
        self.calculate_point_properties(&frames);
        let mut applied = self.point_constraint_part.solve_position_constraint(bodies, baumgarte);
        if applied {
            frames = [BodyFrame::new(bodies[0]), BodyFrame::new(bodies[1])];
        }
        self.calculate_rotation_properties(&frames);
        applied |= self.rotation_constraint_part.solve_position_constraint(bodies, baumgarte);
        if self.has_limits && self.limits_spring_settings.frequency <= 0.0 {
            self.calculate_a1_and_theta(bodies);
            self.calculate_limits_properties(bodies, delta_time);
            if self.rotation_limits_constraint_part.is_active() {
                let c = self.get_closest_limit().1;
                applied |= self.rotation_limits_constraint_part.solve_position_constraint(bodies, c, baumgarte);
            }
        }
        applied
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.motor_constraint_part.save_state(stream)?;
        self.rotation_constraint_part.save_state(stream)?;
        self.point_constraint_part.save_state(stream)?;
        self.rotation_limits_constraint_part.save_state(stream)?;
        self.motor_state.save_binary_state(stream)?;
        self.target_angular_velocity.save_binary_state(stream)?;
        self.target_angle.save_binary_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        let stream = &mut StreamIn::without_factory(stream);
        self.motor_constraint_part.restore_state(stream)?;
        self.rotation_constraint_part.restore_state(stream)?;
        self.point_constraint_part.restore_state(stream)?;
        self.rotation_limits_constraint_part.restore_state(stream)?;
        self.motor_state.restore_binary_state(stream)?;
        self.target_angular_velocity.restore_binary_state(stream)?;
        self.target_angle.restore_binary_state(stream)
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        Some(Arc::new(HingeConstraintSettings {
            base: TwoBodyConstraintSettingsBase { base: self.base.to_constraint_settings() },
            space: EConstraintSpace::LocalToBodyCOM,
            point1: self.local_space_position1.into(),
            hinge_axis1: self.reference.local_space_hinge_axis1,
            normal_axis1: self.local_space_normal_axis1,
            point2: self.local_space_position2.into(),
            hinge_axis2: self.local_space_hinge_axis2,
            normal_axis2: self.local_space_normal_axis2,
            limits_min: self.limits_min,
            limits_max: self.limits_max,
            limits_spring_settings: self.limits_spring_settings,
            max_friction_torque: self.max_friction_torque,
            motor_settings: self.motor_settings,
        }))
    }
}

impl TwoBodyConstraint for HingeConstraint {
    fn get_body1(&self) -> BodyID {
        self.reference.body1
    }

    fn get_body2(&self) -> BodyID {
        self.reference.body2
    }

    fn get_constraint_to_body1_matrix(&self) -> Mat44 {
        constraint_to_body(
            self.reference.local_space_hinge_axis1,
            self.local_space_normal_axis1,
            self.local_space_position1,
        )
    }

    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        constraint_to_body(self.local_space_hinge_axis2, self.local_space_normal_axis2, self.local_space_position2)
    }
}
