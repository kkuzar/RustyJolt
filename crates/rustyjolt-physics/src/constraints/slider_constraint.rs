// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, Quat, RVec3, Real, Vec3, Vec4, Vector, clamp};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result;
use std::sync::Arc;

/// What [`SliderConstraint::get_current_position`] needs, without the constraint.
#[derive(Clone, Copy, Debug)]
pub struct SliderReference {
    /// Body 1 of the slider.
    pub body1: BodyID,
    /// Body 2 of the slider.
    pub body2: BodyID,
    /// The position on body 1 relative to its center of mass.
    pub local_space_position1: Vec3,
    /// The position on body 2 relative to its center of mass.
    pub local_space_position2: Vec3,
    /// The slider axis relative to body 1.
    pub local_space_slider_axis1: Vec3,
}

impl SliderReference {
    /// See [`SliderConstraint::get_current_position`].
    pub fn get_current_position(&self, body1: BodyRef, body2: BodyRef) -> f32 {
        debug_assert!(body1.get_id() == self.body1 && body2.get_id() == self.body2);
        let r1 = body1.get_rotation() * self.local_space_position1;
        let r2 = body2.get_rotation() * self.local_space_position2;
        let u = Vec3::from(body2.get_center_of_mass_position() - body1.get_center_of_mass_position()) + r2 - r1;
        u.dot(body1.get_rotation() * self.local_space_slider_axis1)
    }

    /// See [`Constraint::notify_shape_changed`].
    pub fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        if id == self.body1 && !id.is_invalid() {
            self.local_space_position1 -= delta_com;
        } else if id == self.body2 && !id.is_invalid() {
            self.local_space_position2 -= delta_com;
        }
    }
}

/// Removes all degrees of freedom but the translation along one axis.
#[derive(Clone)]
pub struct SliderConstraint {
    base: ConstraintBase,
    reference: SliderReference,
    /// Two axes of body 1 perpendicular to the slider axis.
    local_space_normal1: Vec3,
    local_space_normal2: Vec3,
    /// The inverse of the rotation from body 1 to body 2.
    inv_initial_orientation: Quat,
    has_limits: bool,
    limits_min: f32,
    limits_max: f32,
    limits_spring_settings: SpringSettings,
    max_friction_force: f32,
    motor_settings: MotorSettings,
    motor_state: EMotorState,
    target_velocity: f32,
    target_position: f32,
    /// The position on body 2 relative to the center of mass of body 1 in world space.
    r1_plus_u: Vec3,
    r2: Vec3,
    /// From the position on body 1 to that on body 2.
    u: Vec3,
    world_space_slider_axis: Vec3,
    n1: Vec3,
    n2: Vec3,
    /// The current position.
    d: f32,
    position_constraint_part: DualAxisConstraintPart,
    rotation_constraint_part: RotationEulerConstraintPart,
    position_limits_constraint_part: AxisConstraintPart,
    motor_constraint_part: AxisConstraintPart,
    /// Set at the start of each step.
    bodies: SolverBodies,
}

/// The body that can move, or the point between both that is closer to the lightest.
fn detect_point(body1: BodyRef, body2: BodyRef) -> RVec3 {
    let (position1, position2) = (body1.get_center_of_mass_position(), body2.get_center_of_mass_position());
    if !body1.can_be_kinematic_or_dynamic() {
        return position2;
    }
    if !body2.can_be_kinematic_or_dynamic() {
        return position1;
    }
    let [inv_m1, inv_m2] = [body1, body2].map(|body| Real::from(body.get_inverse_mass_unchecked()));
    let total_inv_mass = inv_m1 + inv_m2;
    if total_inv_mass != 0.0 { (inv_m1 * position1 + inv_m2 * position2) / total_inv_mass } else { position1 }
}

impl SliderConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &SliderConstraintSettings) -> Self {
        let limits_spring_settings = settings.limits_spring_settings;
        debug_assert!(
            settings.limits_min != settings.limits_max || limits_spring_settings.frequency > 0.0,
            "better use a fixed constraint"
        );
        let mut inv_initial_orientation = RotationEulerConstraintPart::get_inv_initial_orientation_xy(
            settings.slider_axis1,
            settings.normal_axis1,
            settings.slider_axis2,
            settings.normal_axis2,
        );
        let (mut point1, mut point2) = (settings.point1, settings.point2);
        let (mut slider_axis1, mut normal1) = (settings.slider_axis1, settings.normal_axis1);
        if settings.space == EConstraintSpace::WorldSpace {
            if settings.auto_detect_point {
                point1 = detect_point(body1, body2);
                point2 = point1;
            }
            let inv_transform1 = body1.get_inverse_center_of_mass_transform();
            point1 = inv_transform1 * point1;
            point2 = body2.get_inverse_center_of_mass_transform() * point2;
            slider_axis1 = inv_transform1.multiply_3x3(slider_axis1).normalized();
            normal1 = inv_transform1.multiply_3x3(normal1).normalized();
            // The orientation was that of the axes in world space
            inv_initial_orientation =
                body2.get_rotation().conjugated() * inv_initial_orientation * body1.get_rotation();
        }
        let mut constraint = Self {
            base: ConstraintBase::new(&settings.base.base),
            reference: SliderReference {
                body1: body1.get_id(),
                body2: body2.get_id(),
                local_space_position1: point1.into(),
                local_space_position2: point2.into(),
                local_space_slider_axis1: slider_axis1,
            },
            local_space_normal1: normal1,
            local_space_normal2: slider_axis1.cross(normal1),
            inv_initial_orientation,
            has_limits: false,
            limits_min: 0.0,
            limits_max: 0.0,
            limits_spring_settings,
            max_friction_force: settings.max_friction_force,
            motor_settings: settings.motor_settings,
            motor_state: EMotorState::Off,
            target_velocity: 0.0,
            target_position: 0.0,
            r1_plus_u: Vec3::zero(),
            r2: Vec3::zero(),
            u: Vec3::zero(),
            world_space_slider_axis: Vec3::zero(),
            n1: Vec3::zero(),
            n2: Vec3::zero(),
            d: 0.0,
            position_constraint_part: DualAxisConstraintPart::default(),
            rotation_constraint_part: RotationEulerConstraintPart::default(),
            position_limits_constraint_part: AxisConstraintPart::default(),
            motor_constraint_part: AxisConstraintPart::default(),
            bodies: SolverBodies::default(),
        };
        constraint.set_limits(settings.limits_min, settings.limits_max);
        constraint
    }

    /// The distance from the rest position (unit: m). See [`PhysicsSystem::with_constraint_and_bodies`].
    pub fn get_current_position(&self, body1: BodyRef, body2: BodyRef) -> f32 {
        self.reference.get_current_position(body1, body2)
    }

    /// For [`RackAndPinionConstraint::set_constraints`]. It is a copy: after a change of a
    /// shape, call [`Constraint::notify_shape_changed`] for the slider and for the rack, and do not set it again.
    pub fn get_reference(&self) -> SliderReference {
        self.reference
    }

    /// Sets the maximum force of the friction (unit: N).
    pub fn set_max_friction_force(&mut self, friction_force: f32) {
        self.max_friction_force = friction_force;
    }

    /// The maximum force of the friction (unit: N).
    pub fn get_max_friction_force(&self) -> f32 {
        self.max_friction_force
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

    /// Sets the target of the motor (unit: m/s).
    pub fn set_target_velocity(&mut self, velocity: f32) {
        self.target_velocity = velocity;
    }

    /// The target velocity of the motor (unit: m/s).
    pub fn get_target_velocity(&self) -> f32 {
        self.target_velocity
    }

    /// Sets the target of the motor (unit: m), clamped to the limits.
    pub fn set_target_position(&mut self, position: f32) {
        self.target_position =
            if self.has_limits { clamp(position, self.limits_min, self.limits_max) } else { position };
    }

    /// The target position of the motor (unit: m).
    pub fn get_target_position(&self) -> f32 {
        self.target_position
    }

    /// Sets the limits (unit: m): the minimum at most 0 and the maximum at least 0.
    pub fn set_limits(&mut self, limits_min: f32, limits_max: f32) {
        debug_assert!(limits_min <= 0.0 && limits_max >= 0.0);
        (self.limits_min, self.limits_max) = (limits_min, limits_max);
        self.has_limits = limits_min != -f32::MAX || limits_max != f32::MAX;
    }

    /// The minimum position (unit: m).
    pub fn get_limits_min(&self) -> f32 {
        self.limits_min
    }

    /// The maximum position (unit: m).
    pub fn get_limits_max(&self) -> f32 {
        self.limits_max
    }

    /// If the position is limited.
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

    /// The linear impulses of the last step perpendicular to the axis.
    pub fn get_total_lambda_position(&self) -> Vector<2> {
        self.position_constraint_part.get_total_lambda()
    }

    /// The linear impulse of the last step of the limits.
    pub fn get_total_lambda_position_limits(&self) -> f32 {
        self.position_limits_constraint_part.get_total_lambda()
    }

    /// The angular impulse of the last step.
    pub fn get_total_lambda_rotation(&self) -> Vec3 {
        self.rotation_constraint_part.get_total_lambda()
    }

    /// The linear impulse of the last step of the motor or friction.
    pub fn get_total_lambda_motor(&self) -> f32 {
        self.motor_constraint_part.get_total_lambda()
    }

    #[inline]
    fn calculate_r1_r2_u(&mut self, bodies: &[BodyStep; 2], [rotation1, rotation2]: [Mat44; 2]) {
        let r1 = rotation1 * self.reference.local_space_position1;
        self.r2 = rotation2 * self.reference.local_space_position2;
        let [position1, position2] = bodies.map(|body| body.get_center_of_mass_position());
        self.u = Vec3::from(position2 - position1) + self.r2 - r1;
        self.r1_plus_u = r1 + self.u;
    }

    #[inline]
    fn calculate_position_properties(&mut self, bodies: &[BodyStep; 2], [rotation1, rotation2]: [Mat44; 2]) {
        self.n1 = rotation1 * self.local_space_normal1;
        self.n2 = rotation1 * self.local_space_normal2;
        self.position_constraint_part.calculate_constraint_properties(
            bodies,
            rotation1,
            self.r1_plus_u,
            rotation2,
            self.r2,
            self.n1,
            self.n2,
        );
    }

    #[inline]
    fn calculate_sliding_axis_and_position(&mut self, rotation1: Mat44) {
        if self.has_limits || self.motor_state != EMotorState::Off || self.max_friction_force > 0.0 {
            self.world_space_slider_axis = rotation1 * self.reference.local_space_slider_axis1;
            self.d = self.u.dot(self.world_space_slider_axis);
        }
    }

    fn get_distance_to_limit(&self) -> f32 {
        self.d - if self.d <= self.limits_min { self.limits_min } else { self.limits_max }
    }

    #[inline]
    fn calculate_limits_properties(&mut self, bodies: &[BodyStep; 2], delta_time: f32) {
        if self.has_limits && (self.d <= self.limits_min || self.d >= self.limits_max) {
            let c = self.get_distance_to_limit();
            self.position_limits_constraint_part.calculate_constraint_properties_with_settings_for_limit(
                delta_time,
                bodies,
                self.r1_plus_u,
                self.r2,
                self.world_space_slider_axis,
                0.0,
                c,
                &self.limits_spring_settings,
            );
        } else {
            self.position_limits_constraint_part.deactivate();
        }
    }

    #[inline]
    fn calculate_motor_properties(&mut self, bodies: &[BodyStep; 2], delta_time: f32) {
        let part = &mut self.motor_constraint_part;
        let spring_settings = &self.motor_settings.spring_settings;
        let (r1_plus_u, r2, axis) = (self.r1_plus_u, self.r2, self.world_space_slider_axis);
        let (is_active, bias) = match self.motor_state {
            EMotorState::Off => (self.max_friction_force > 0.0, 0.0),
            EMotorState::Velocity => (true, -self.target_velocity),
            EMotorState::Position => (spring_settings.has_stiffness(), 0.0),
            EMotorState::PositionAndVelocity => (spring_settings.has_stiffness_or_damping(), -self.target_velocity),
        };
        if !is_active {
            part.deactivate();
        } else if self.motor_state.is_position_motor() {
            let c = self.d - self.target_position;
            part.calculate_constraint_properties_with_settings_for_motor(
                delta_time,
                bodies,
                r1_plus_u,
                r2,
                axis,
                bias,
                c,
                spring_settings,
            );
        } else {
            part.calculate_constraint_properties(bodies, r1_plus_u, r2, axis, bias);
        }
    }
}

impl Constraint for SliderConstraint {
    two_body_constraint!(Slider);

    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        self.reference.notify_shape_changed(id, delta_com);
    }

    fn reset_warm_start(&mut self) {
        self.motor_constraint_part.deactivate();
        self.position_constraint_part.deactivate();
        self.rotation_constraint_part.deactivate();
        self.position_limits_constraint_part.deactivate();
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) {
        let bodies = &two_bodies([self.get_body1(), self.get_body2()], bodies);
        self.bodies = SolverBodies::new(bodies);
        let rotations = bodies.map(|body| Mat44::rotation(body.get_rotation()));
        self.calculate_r1_r2_u(bodies, rotations);
        self.calculate_position_properties(bodies, rotations);
        self.rotation_constraint_part.calculate_constraint_properties(bodies, rotations[0], rotations[1]);
        self.calculate_sliding_axis_and_position(rotations[0]);
        self.calculate_limits_properties(bodies, delta_time);
        self.calculate_motor_properties(bodies, delta_time);
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        let velocities = &mut self.bodies.load(bodies);
        let axis = self.world_space_slider_axis;
        self.motor_constraint_part.warm_start(velocities, axis, warm_start_impulse_ratio);
        self.position_constraint_part.warm_start(velocities, self.n1, self.n2, warm_start_impulse_ratio);
        self.rotation_constraint_part.warm_start(velocities, warm_start_impulse_ratio);
        self.position_limits_constraint_part.warm_start(velocities, axis, warm_start_impulse_ratio);
        velocities.store_all(bodies);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) -> bool {
        let velocities = &mut self.bodies.load(bodies);
        let axis = self.world_space_slider_axis;
        let mut applied = false;
        if self.motor_constraint_part.is_active() {
            let (min_lambda, max_lambda) = if self.motor_state == EMotorState::Off {
                let max_lambda = self.max_friction_force * delta_time;
                (-max_lambda, max_lambda)
            } else {
                let settings = &self.motor_settings;
                (delta_time * settings.min_force_limit, delta_time * settings.max_force_limit)
            };
            applied |= self.motor_constraint_part.solve_velocity_constraint(velocities, axis, min_lambda, max_lambda);
        }
        applied |= self.position_constraint_part.solve_velocity_constraint(velocities, self.n1, self.n2);
        applied |= self.rotation_constraint_part.solve_velocity_constraint(velocities);
        if self.position_limits_constraint_part.is_active() {
            let (min_lambda, max_lambda) = if self.limits_min == self.limits_max {
                (-f32::MAX, f32::MAX)
            } else if self.d <= self.limits_min {
                (0.0, f32::MAX)
            } else {
                (-f32::MAX, 0.0)
            };
            let part = &mut self.position_limits_constraint_part;
            applied |= part.solve_velocity_constraint(velocities, axis, min_lambda, max_lambda);
        }
        velocities.store_all(bodies);
        applied
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, delta_time: f32, baumgarte: f32) -> bool {
        // The motor works only on the velocities
        let bodies = &two_bodies([self.get_body1(), self.get_body2()], bodies);
        let get_rotations = || bodies.map(|body| Mat44::rotation(body.get_rotation()));
        let rotations = get_rotations();
        self.calculate_r1_r2_u(bodies, rotations);
        self.calculate_position_properties(bodies, rotations);
        let part = &self.position_constraint_part;
        let mut applied = part.solve_position_constraint(bodies, self.u, self.n1, self.n2, baumgarte);
        let [rotation1, rotation2] = get_rotations();
        self.rotation_constraint_part.calculate_constraint_properties(bodies, rotation1, rotation2);
        let inv_initial_orientation = self.inv_initial_orientation;
        applied |= self.rotation_constraint_part.solve_position_constraint(bodies, inv_initial_orientation, baumgarte);
        if self.has_limits && self.limits_spring_settings.frequency <= 0.0 {
            let rotations = get_rotations();
            self.calculate_r1_r2_u(bodies, rotations);
            self.calculate_sliding_axis_and_position(rotations[0]);
            self.calculate_limits_properties(bodies, delta_time);
            if self.position_limits_constraint_part.is_active() {
                let (axis, c) = (self.world_space_slider_axis, self.get_distance_to_limit());
                applied |= self.position_limits_constraint_part.solve_position_constraint(bodies, axis, c, baumgarte);
            }
        }
        applied
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.motor_constraint_part.save_state(stream)?;
        self.position_constraint_part.save_state(stream)?;
        self.rotation_constraint_part.save_state(stream)?;
        self.position_limits_constraint_part.save_state(stream)?;
        self.motor_state.save_binary_state(stream)?;
        self.target_velocity.save_binary_state(stream)?;
        self.target_position.save_binary_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        let stream = &mut StreamIn::without_factory(stream);
        self.motor_constraint_part.restore_state(stream)?;
        self.position_constraint_part.restore_state(stream)?;
        self.rotation_constraint_part.restore_state(stream)?;
        self.position_limits_constraint_part.restore_state(stream)?;
        self.motor_state.restore_binary_state(stream)?;
        self.target_velocity.restore_binary_state(stream)?;
        self.target_position.restore_binary_state(stream)
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        let (slider_axis1, normal_axis1) = (self.reference.local_space_slider_axis1, self.local_space_normal1);
        let inv_initial_rotation = Mat44::rotation(self.inv_initial_orientation);
        Some(Arc::new(SliderConstraintSettings {
            base: TwoBodyConstraintSettingsBase { base: self.base.to_constraint_settings() },
            space: EConstraintSpace::LocalToBodyCOM,
            auto_detect_point: false,
            point1: self.reference.local_space_position1.into(),
            slider_axis1,
            normal_axis1,
            point2: self.reference.local_space_position2.into(),
            slider_axis2: inv_initial_rotation.multiply_3x3(slider_axis1),
            normal_axis2: inv_initial_rotation.multiply_3x3(normal_axis1),
            limits_min: self.limits_min,
            limits_max: self.limits_max,
            limits_spring_settings: self.limits_spring_settings,
            max_friction_force: self.max_friction_force,
            motor_settings: self.motor_settings,
        }))
    }
}

impl TwoBodyConstraint for SliderConstraint {
    fn get_body1(&self) -> BodyID {
        self.reference.body1
    }

    fn get_body2(&self) -> BodyID {
        self.reference.body2
    }

    fn get_constraint_to_body1_matrix(&self) -> Mat44 {
        let axes = [self.reference.local_space_slider_axis1, self.local_space_normal1, self.local_space_normal2];
        let [x, y, z] = axes.map(|v| Vec4::from_vec3(v, 0.0));
        Mat44::with_translation(x, y, z, self.reference.local_space_position1)
    }

    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        let rotation = Mat44::rotation(self.inv_initial_orientation);
        let mut matrix = rotation.multiply_3x3_mat(self.get_constraint_to_body1_matrix());
        matrix.set_translation(self.reference.local_space_position2);
        matrix
    }
}
