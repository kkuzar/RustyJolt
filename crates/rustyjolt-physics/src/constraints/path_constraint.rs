// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

#[cfg(feature = "debug-renderer")]
#[path = "draw/path.rs"]
mod draw;

use super::two_body_constraint;
use crate::*;
use rustyjolt_math::{Mat44, Quat, Vec3, Vec4, Vector};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result;
use std::sync::Arc;

/// Moves body 2 along a path that is attached to body 1.
#[derive(Clone)]
pub struct PathConstraint {
    base: ConstraintBase,
    body1: BodyID,
    body2: BodyID,
    path: Option<Arc<dyn PathConstraintPath>>,
    /// From the space of the path to that of the center of mass of the body.
    path_to_body1: Mat44,
    path_to_body2: Mat44,
    rotation_constraint_type: EPathRotationConstraintType,
    max_friction_force: f32,
    position_motor_settings: MotorSettings,
    position_motor_state: EMotorState,
    target_velocity: f32,
    target_path_fraction: f32,
    path_fraction: f32,
    /// C++: `mR1`. To draw.
    #[cfg(feature = "debug-renderer")]
    r1: Vec3,
    /// From the center of mass of body 2 to the point where the constraint acts, in world space.
    /// Only `r1_plus_u` is needed to solve.
    r2: Vec3,
    /// The same for body 1, plus the distance from the path to body 2 (C++ `mR1 + mU`).
    r1_plus_u: Vec3,
    u: Vec3,
    tangent: Vec3,
    normal: Vec3,
    binormal: Vec3,
    /// Only for the types `ConstrainToPath` and `FullyConstrained`.
    inv_initial_orientation: Quat,
    position_constraint_part: DualAxisConstraintPart,
    position_limits_constraint_part: AxisConstraintPart,
    position_motor_constraint_part: AxisConstraintPart,
    hinge_constraint_part: HingeRotationConstraintPart,
    rotation_constraint_part: RotationEulerConstraintPart,
    /// Set at the start of each step.
    bodies: SolverBodies,
}

/// The tangent, binormal and normal of a point of a path, and `translation`.
fn frame(point: &PathPoint, translation: Vec4) -> Mat44 {
    let [x, y, z] = [point.tangent, point.binormal, point.normal].map(|v| Vec4::from_vec3(v, 0.0));
    Mat44::new(x, y, z, translation)
}

impl PathConstraint {
    /// Creates the constraint, see [`TwoBodyConstraintSettings::create`].
    pub fn new(body1: BodyRef, body2: BodyRef, settings: &PathConstraintSettings) -> Self {
        let position = settings.path_position - body1.get_shape().get_center_of_mass();
        let mut constraint = Self {
            base: ConstraintBase::new(&settings.base.base),
            body1: body1.get_id(),
            body2: body2.get_id(),
            path: None,
            path_to_body1: Mat44::rotation_translation(settings.path_rotation, position),
            path_to_body2: Mat44::identity(),
            rotation_constraint_type: settings.rotation_constraint_type,
            max_friction_force: settings.max_friction_force,
            position_motor_settings: settings.position_motor_settings,
            position_motor_state: EMotorState::Off,
            target_velocity: 0.0,
            target_path_fraction: 0.0,
            path_fraction: 0.0,
            #[cfg(feature = "debug-renderer")]
            r1: Vec3::zero(),
            r2: Vec3::zero(),
            r1_plus_u: Vec3::zero(),
            u: Vec3::zero(),
            tangent: Vec3::zero(),
            normal: Vec3::zero(),
            binormal: Vec3::zero(),
            inv_initial_orientation: Quat::identity(),
            position_constraint_part: DualAxisConstraintPart::default(),
            position_limits_constraint_part: AxisConstraintPart::default(),
            position_motor_constraint_part: AxisConstraintPart::default(),
            hinge_constraint_part: HingeRotationConstraintPart::default(),
            rotation_constraint_part: RotationEulerConstraintPart::default(),
            bodies: SolverBodies::default(),
        };
        constraint.set_path(settings.path.clone(), settings.path_fraction, body1, body2);
        constraint
    }

    /// Replaces the path. Body 2 is then at `path_fraction`. See [`PhysicsSystem::with_constraint_and_bodies`].
    pub fn set_path(
        &mut self,
        path: Option<Arc<dyn PathConstraintPath>>,
        path_fraction: f32,
        body1: BodyRef,
        body2: BodyRef,
    ) {
        debug_assert!(body1.get_id() == self.body1 && body2.get_id() == self.body2);
        self.path = path;
        self.path_fraction = path_fraction;
        let Some(path) = &self.path else { return };
        let point = path.get_point_on_path(path_fraction);
        let cp_to_body1 = self.path_to_body1 * frame(&point, Vec4::from_vec3(point.position, 1.0));
        let body1_to_body2 = body2.get_inverse_center_of_mass_transform() * body1.get_center_of_mass_transform();
        self.path_to_body2 = body1_to_body2.to_mat44() * cp_to_body1;
        if self.rotation_constraint_type == EPathRotationConstraintType::FullyConstrained {
            self.inv_initial_orientation = RotationEulerConstraintPart::get_inv_initial_orientation(body1, body2);
        }
    }

    /// The path.
    pub fn get_path(&self) -> Option<&Arc<dyn PathConstraintPath>> {
        self.path.as_ref()
    }

    /// The present place on the path, from 0 to [`PathConstraintPath::get_path_max_fraction`].
    pub fn get_path_fraction(&self) -> f32 {
        self.path_fraction
    }

    /// Sets the maximum force of the friction (unit: N).
    pub fn set_max_friction_force(&mut self, friction_force: f32) {
        self.max_friction_force = friction_force;
    }

    /// The maximum force of the friction (unit: N).
    pub fn get_max_friction_force(&self) -> f32 {
        self.max_friction_force
    }

    /// The settings of the motor along the path.
    pub fn get_position_motor_settings(&self) -> &MotorSettings {
        &self.position_motor_settings
    }

    /// The settings of the motor, to change them.
    pub fn get_position_motor_settings_mut(&mut self) -> &mut MotorSettings {
        &mut self.position_motor_settings
    }

    /// Turns the motor on or off. Its settings must be valid.
    pub fn set_position_motor_state(&mut self, state: EMotorState) {
        debug_assert!(state == EMotorState::Off || self.position_motor_settings.is_valid());
        self.position_motor_state = state;
    }

    /// What the motor does.
    pub fn get_position_motor_state(&self) -> EMotorState {
        self.position_motor_state
    }

    /// Sets the target velocity of the motor (unit: m/s).
    pub fn set_target_velocity(&mut self, velocity: f32) {
        self.target_velocity = velocity;
    }

    /// The target velocity of the motor (unit: m/s).
    pub fn get_target_velocity(&self) -> f32 {
        self.target_velocity
    }

    /// Sets the target place on the path. It must be on the path when the path is not a loop.
    pub fn set_target_path_fraction(&mut self, fraction: f32) {
        debug_assert!(
            self.path
                .as_ref()
                .is_none_or(|path| { path.is_looping() || (0.0..=path.get_path_max_fraction()).contains(&fraction) })
        );
        self.target_path_fraction = fraction;
    }

    /// The target place on the path.
    pub fn get_target_path_fraction(&self) -> f32 {
        self.target_path_fraction
    }

    /// The linear impulses of the last step perpendicular to the path.
    pub fn get_total_lambda_position(&self) -> Vector<2> {
        self.position_constraint_part.get_total_lambda()
    }

    /// The linear impulse of the last step at the ends of the path.
    pub fn get_total_lambda_position_limits(&self) -> f32 {
        self.position_limits_constraint_part.get_total_lambda()
    }

    /// The linear impulse of the last step of the motor or friction.
    pub fn get_total_lambda_motor(&self) -> f32 {
        self.position_motor_constraint_part.get_total_lambda()
    }

    /// The angular impulses of the last step when a rotation around one axis is possible.
    pub fn get_total_lambda_rotation_hinge(&self) -> Vector<2> {
        self.hinge_constraint_part.get_total_lambda()
    }

    /// The angular impulse of the last step when no rotation is possible.
    pub fn get_total_lambda_rotation(&self) -> Vec3 {
        self.rotation_constraint_part.get_total_lambda()
    }

    /// The distance along the path from the target to the present place. In a loop, the shorter way.
    fn calculate_constraint_value(&self, path: &dyn PathConstraintPath) -> f32 {
        let mut c = self.path_fraction - self.target_path_fraction;
        let max_fraction = path.get_path_max_fraction();
        // An empty loop has no length, C++ gives NaN
        if path.is_looping() && max_fraction > 0.0 {
            c %= max_fraction;
            let half_max_fraction = 0.5 * max_fraction;
            if c > half_max_fraction {
                c -= max_fraction;
            } else if c < -half_max_fraction {
                c += max_fraction;
            }
        }
        c
    }

    fn calculate_constraint_properties(&mut self, bodies: &[BodyStep; 2], delta_time: f32) {
        let Some(path) = self.path.as_deref() else { return };
        let transform1 = bodies[0].get_center_of_mass_transform();
        let transform2 = bodies[1].get_center_of_mass_transform();
        let path_to_world_1 = transform1 * self.path_to_body1;
        // The transform of the point on the path where body 2 is attached
        let path_to_world_2 = transform2 * self.path_to_body2;

        let position2 = path_to_world_2.get_translation();
        let position2_local_to_path = Vec3::from(path_to_world_1.inversed_rotation_translation() * position2);
        self.path_fraction = path.get_closest_point(position2_local_to_path, self.path_fraction);
        let point = path.get_point_on_path(self.path_fraction);

        let path_point_ws = path_to_world_1 * point.position;
        let r1 = Vec3::from(path_point_ws - bodies[0].get_center_of_mass_position());
        self.r2 = Vec3::from(position2 - bodies[1].get_center_of_mass_position());
        self.u = Vec3::from(position2 - path_point_ws);
        self.r1_plus_u = r1 + self.u;
        #[cfg(feature = "debug-renderer")]
        {
            self.r1 = r1;
        }
        self.normal = path_to_world_1.multiply_3x3(point.normal);
        self.binormal = path_to_world_1.multiply_3x3(point.binormal);
        self.tangent = path_to_world_1.multiply_3x3(point.tangent);
        let (rotation1, rotation2) = (transform1.get_rotation(), transform2.get_rotation());
        let (r1_plus_u, r2, tangent) = (self.r1_plus_u, self.r2, self.tangent);

        self.position_constraint_part.calculate_constraint_properties(
            bodies,
            rotation1,
            r1_plus_u,
            rotation2,
            r2,
            self.normal,
            self.binormal,
        );

        // At an end of an open path
        let at_end = |path: &dyn PathConstraintPath| {
            self.path_fraction <= 0.0 || self.path_fraction >= path.get_path_max_fraction()
        };
        if !path.is_looping() && at_end(path) {
            self.position_limits_constraint_part.calculate_constraint_properties(bodies, r1_plus_u, r2, tangent, 0.0);
        } else {
            self.position_limits_constraint_part.deactivate();
        }

        // The axis of both bodies that stays equal
        use EPathRotationConstraintType::*;
        let hinge_axes = match self.rotation_constraint_type {
            Free => None,
            ConstrainAroundTangent => Some((tangent, path_to_world_2.get_axis_x())),
            ConstrainAroundNormal => Some((self.normal, path_to_world_2.get_axis_z())),
            ConstrainAroundBinormal => Some((self.binormal, path_to_world_2.get_axis_y())),
            ConstrainToPath => {
                // The inverse of the rotation from body 1 to body 2 at this place of the path
                let closest_point = self.path_to_body1.multiply_3x3_mat(frame(&point, Vec4::zero()));
                self.inv_initial_orientation =
                    self.path_to_body2.multiply_3x3_right_transposed(closest_point).get_quaternion();
                None
            }
            FullyConstrained => None,
        };
        if let Some((axis1, axis2)) = hinge_axes {
            self.hinge_constraint_part.calculate_constraint_properties(bodies, rotation1, axis1, rotation2, axis2);
        }
        if matches!(self.rotation_constraint_type, ConstrainToPath | FullyConstrained) {
            self.rotation_constraint_part.calculate_constraint_properties(bodies, rotation1, rotation2);
        }

        // The motor along the path, or the friction
        let part = &mut self.position_motor_constraint_part;
        let spring_settings = &self.position_motor_settings.spring_settings;
        let (is_active, bias) = match self.position_motor_state {
            EMotorState::Off => (self.max_friction_force > 0.0, 0.0),
            EMotorState::Velocity => (true, -self.target_velocity),
            EMotorState::Position => (spring_settings.has_stiffness(), 0.0),
            EMotorState::PositionAndVelocity => (spring_settings.has_stiffness_or_damping(), -self.target_velocity),
        };
        if !is_active {
            part.deactivate();
        } else if self.position_motor_state.is_position_motor() {
            let spring_settings = *spring_settings;
            let c = self.calculate_constraint_value(path);
            self.position_motor_constraint_part.calculate_constraint_properties_with_settings_for_motor(
                delta_time,
                bodies,
                r1_plus_u,
                r2,
                tangent,
                bias,
                c,
                &spring_settings,
            );
        } else {
            part.calculate_constraint_properties(bodies, r1_plus_u, r2, tangent, bias);
        }
    }

    /// The limits of the impulse at the end where body 2 is.
    fn end_limits(&self) -> (f32, f32) {
        if self.path_fraction <= 0.0 { (0.0, f32::MAX) } else { (-f32::MAX, 0.0) }
    }
}

impl Constraint for PathConstraint {
    two_body_constraint!(@ Path);

    fn is_active(&self, bodies: Bodies) -> bool {
        (self as &dyn TwoBodyConstraint).two_bodies_active(bodies) && self.path.is_some()
    }

    fn notify_shape_changed(&mut self, id: BodyID, delta_com: Vec3) {
        let matrix = if id == self.body1 && !id.is_invalid() {
            &mut self.path_to_body1
        } else if id == self.body2 && !id.is_invalid() {
            &mut self.path_to_body2
        } else {
            return;
        };
        matrix.set_translation(matrix.get_translation() - delta_com);
    }

    fn reset_warm_start(&mut self) {
        self.position_motor_constraint_part.deactivate();
        self.position_constraint_part.deactivate();
        self.position_limits_constraint_part.deactivate();
        self.hinge_constraint_part.deactivate();
        self.rotation_constraint_part.deactivate();
    }

    fn setup_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) {
        let bodies = &two_bodies([self.body1, self.body2], bodies);
        self.bodies = SolverBodies::new(bodies);
        self.calculate_constraint_properties(bodies, delta_time);
    }

    fn warm_start_velocity_constraint(&mut self, bodies: Bodies, warm_start_impulse_ratio: f32) {
        let velocities = &mut self.bodies.load(bodies);
        let (tangent, ratio) = (self.tangent, warm_start_impulse_ratio);
        self.position_motor_constraint_part.warm_start(velocities, tangent, ratio);
        self.position_constraint_part.warm_start(velocities, self.normal, self.binormal, ratio);
        self.position_limits_constraint_part.warm_start(velocities, tangent, ratio);
        use EPathRotationConstraintType::*;
        match self.rotation_constraint_type {
            Free => {}
            ConstrainAroundTangent | ConstrainAroundNormal | ConstrainAroundBinormal => {
                self.hinge_constraint_part.warm_start(velocities, ratio)
            }
            ConstrainToPath | FullyConstrained => self.rotation_constraint_part.warm_start(velocities, ratio),
        }
        velocities.store_all(bodies);
    }

    fn solve_velocity_constraint(&mut self, bodies: Bodies, delta_time: f32) -> bool {
        let velocities = &mut self.bodies.load(bodies);
        let tangent = self.tangent;
        let mut applied = false;
        if self.position_motor_constraint_part.is_active() {
            let (min_lambda, max_lambda) = if self.position_motor_state == EMotorState::Off {
                let max_lambda = self.max_friction_force * delta_time;
                (-max_lambda, max_lambda)
            } else {
                let settings = &self.position_motor_settings;
                (delta_time * settings.min_force_limit, delta_time * settings.max_force_limit)
            };
            let part = &mut self.position_motor_constraint_part;
            applied |= part.solve_velocity_constraint(velocities, tangent, min_lambda, max_lambda);
        }
        applied |= self.position_constraint_part.solve_velocity_constraint(velocities, self.normal, self.binormal);
        if self.position_limits_constraint_part.is_active() {
            let (min_lambda, max_lambda) = self.end_limits();
            let part = &mut self.position_limits_constraint_part;
            applied |= part.solve_velocity_constraint(velocities, tangent, min_lambda, max_lambda);
        }
        // As in C++, the velocity does not follow the rotation of the path: the position solver corrects the error
        use EPathRotationConstraintType::*;
        applied |= match self.rotation_constraint_type {
            Free => false,
            ConstrainAroundTangent | ConstrainAroundNormal | ConstrainAroundBinormal => {
                self.hinge_constraint_part.solve_velocity_constraint(velocities)
            }
            ConstrainToPath | FullyConstrained => self.rotation_constraint_part.solve_velocity_constraint(velocities),
        };
        velocities.store_all(bodies);
        applied
    }

    fn solve_position_constraint(&mut self, bodies: Bodies, delta_time: f32, baumgarte: f32) -> bool {
        let bodies = &two_bodies([self.body1, self.body2], bodies);
        // The bodies may have moved
        self.calculate_constraint_properties(bodies, delta_time);
        let (u, tangent) = (self.u, self.tangent);
        let part = &self.position_constraint_part;
        let mut applied = part.solve_position_constraint(bodies, u, self.normal, self.binormal, baumgarte);
        if self.position_limits_constraint_part.is_active() {
            let c = u.dot(tangent);
            applied |= self.position_limits_constraint_part.solve_position_constraint(bodies, tangent, c, baumgarte);
        }
        use EPathRotationConstraintType::*;
        applied |= match self.rotation_constraint_type {
            Free => false,
            ConstrainAroundTangent | ConstrainAroundNormal | ConstrainAroundBinormal => {
                self.hinge_constraint_part.solve_position_constraint(bodies, baumgarte)
            }
            ConstrainToPath | FullyConstrained => {
                let orientation = self.inv_initial_orientation;
                self.rotation_constraint_part.solve_position_constraint(bodies, orientation, baumgarte)
            }
        };
        applied
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)?;
        self.position_constraint_part.save_state(stream)?;
        self.position_limits_constraint_part.save_state(stream)?;
        self.position_motor_constraint_part.save_state(stream)?;
        self.hinge_constraint_part.save_state(stream)?;
        self.rotation_constraint_part.save_state(stream)?;
        self.max_friction_force.save_binary_state(stream)?;
        // C++ writes the memory of `MotorSettings`: 3 bytes after the mode are padding, 0 here
        let m = &self.position_motor_settings;
        m.spring_settings.mode.save_binary_state(stream)?;
        [0_u8; 3].save_binary_state(stream)?;
        let spring = &m.spring_settings;
        [
            spring.frequency,
            spring.damping,
            m.min_force_limit,
            m.max_force_limit,
            m.min_torque_limit,
            m.max_torque_limit,
        ]
        .save_binary_state(stream)?;
        self.position_motor_state.save_binary_state(stream)?;
        self.target_velocity.save_binary_state(stream)?;
        self.target_path_fraction.save_binary_state(stream)?;
        self.path_fraction.save_binary_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)?;
        let stream = &mut StreamIn::without_factory(stream);
        self.position_constraint_part.restore_state(stream)?;
        self.position_limits_constraint_part.restore_state(stream)?;
        self.position_motor_constraint_part.restore_state(stream)?;
        self.hinge_constraint_part.restore_state(stream)?;
        self.rotation_constraint_part.restore_state(stream)?;
        self.max_friction_force.restore_binary_state(stream)?;
        let m = &mut self.position_motor_settings;
        m.spring_settings.mode.restore_binary_state(stream)?;
        let mut padding = [0_u8; 3];
        padding.restore_binary_state(stream)?;
        let spring = &mut m.spring_settings;
        for value in [
            &mut spring.frequency,
            &mut spring.damping,
            &mut m.min_force_limit,
            &mut m.max_force_limit,
            &mut m.min_torque_limit,
            &mut m.max_torque_limit,
        ] {
            value.restore_binary_state(stream)?;
        }
        self.position_motor_state.restore_binary_state(stream)?;
        self.target_velocity.restore_binary_state(stream)?;
        self.target_path_fraction.restore_binary_state(stream)?;
        self.path_fraction.restore_binary_state(stream)
    }

    /// As in C++, a path constraint has none.
    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        None
    }
}

impl TwoBodyConstraint for PathConstraint {
    fn get_body1(&self) -> BodyID {
        self.body1
    }

    fn get_body2(&self) -> BodyID {
        self.body2
    }

    fn get_constraint_to_body1_matrix(&self) -> Mat44 {
        self.path_to_body1
    }

    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        self.path_to_body2
    }
}
