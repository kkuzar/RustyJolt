// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `Wheel.h`.

use crate::*;
use rustyjolt_math::{RVec3, Real, Vec3};
use rustyjolt_stream::{BinaryState, SerializableObject, StreamIn, binary_state, rtti};
use std::io::{Result, Write};
use std::sync::Arc;

/// The description of a wheel, which can be saved with the ObjectStream. The controllers have their own classes, which
/// contain [`WheelSettingsBase`].
pub trait WheelSettings: SerializableObject {
    /// The values that all wheels have.
    fn base(&self) -> &WheelSettingsBase;

    /// The values that all wheels have.
    fn base_mut(&mut self) -> &mut WheelSettingsBase;

    /// Saves the settings. As in C++ there is no hash of the class.
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()>;

    /// Restores what [`save_binary_state`](Self::save_binary_state) saved.
    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()>;
}

/// The values that all [`WheelSettings`] have. It is also the class `WheelSettings` of C++ itself.
#[derive(Clone, Debug)]
pub struct WheelSettingsBase {
    /// The attachment point of the suspension in the space of the body.
    pub position: Vec3,
    /// Where the forces act with [`enable_suspension_force_point`](Self::enable_suspension_force_point).
    pub suspension_force_point: Vec3,
    /// The direction of the suspension in the space of the body, down.
    pub suspension_direction: Vec3,
    /// The direction of the steering axis, up.
    pub steering_axis: Vec3,
    /// Up of the wheel without steering.
    pub wheel_up: Vec3,
    /// Forward of the wheel without steering.
    pub wheel_forward: Vec3,
    /// The length of the suspension when it is raised fully (m).
    pub suspension_min_length: f32,
    /// The length of the suspension without load (m).
    pub suspension_max_length: f32,
    /// The natural length of the spring is the maximum length plus this (m).
    pub suspension_preload_length: f32,
    /// The spring of the suspension.
    pub suspension_spring: SpringSettings,
    /// The radius of the wheel (m).
    pub radius: f32,
    /// The width of the wheel (m).
    pub width: f32,
    /// If the forces act at [`suspension_force_point`](Self::suspension_force_point), not at the contact.
    pub enable_suspension_force_point: bool,
}

impl Default for WheelSettingsBase {
    fn default() -> Self {
        Self {
            position: Vec3::zero(),
            suspension_force_point: Vec3::zero(),
            suspension_direction: Vec3::new(0.0, -1.0, 0.0),
            steering_axis: Vec3::axis_y(),
            wheel_up: Vec3::axis_y(),
            wheel_forward: Vec3::axis_z(),
            suspension_min_length: 0.3,
            suspension_max_length: 0.5,
            suspension_preload_length: 0.0,
            suspension_spring: SpringSettings::new(ESpringMode::FrequencyAndDamping, 1.5, 0.5),
            radius: 0.3,
            width: 0.1,
            enable_suspension_force_point: false,
        }
    }
}

rtti!(WheelSettingsBase, "WheelSettings": dyn WheelSettings {
    "mSuspensionForcePoint": suspension_force_point,
    "mPosition": position,
    "mSuspensionDirection": suspension_direction,
    "mSteeringAxis": steering_axis,
    "mWheelForward": wheel_forward,
    "mWheelUp": wheel_up,
    "mSuspensionMinLength": suspension_min_length,
    "mSuspensionMaxLength": suspension_max_length,
    "mSuspensionPreloadLength": suspension_preload_length,
    "mSuspensionSpringMode": suspension_spring.mode,
    "mSuspensionFrequency": suspension_spring.frequency,
    "mSuspensionDamping": suspension_spring.damping,
    "mRadius": radius,
    "mWidth": width,
    "mEnableSuspensionForcePoint": enable_suspension_force_point,
});
rtti!(dyn WheelSettings, "WheelSettings" { ..WheelSettingsBase });

binary_state!(WheelSettingsBase {
    suspension_force_point,
    position,
    suspension_direction,
    steering_axis,
    wheel_forward,
    wheel_up,
    suspension_min_length,
    suspension_max_length,
    suspension_preload_length,
    suspension_spring,
    radius,
    width,
    enable_suspension_force_point,
});

impl WheelSettings for WheelSettingsBase {
    fn base(&self) -> &WheelSettingsBase {
        self
    }

    fn base_mut(&mut self) -> &mut WheelSettingsBase {
        self
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        BinaryState::save_binary_state(self, stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        BinaryState::restore_binary_state(self, stream)
    }
}

/// As [`BodyRef::get_point_velocity`] at the contact of the wheel, for a chassis that is not static and has the
/// velocities `[linear, angular]`.
#[cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`
pub(crate) fn point_velocity(chassis: BodyRef, [linear, angular]: [Lanes; 2], wheel: &Wheel) -> Vec3 {
    let r = Vec3::from(wheel.contact_position - chassis.get_center_of_mass_position());
    Vec3::from(linear) + Vec3::from(angular).cross(r)
}

/// The state of a wheel that all controllers share. A controller has its own data for each wheel, with the same index.
pub struct Wheel {
    pub(crate) settings: Arc<dyn WheelSettings>,
    /// That of the settings. The solver needs it often, and `base` is a dynamic call.
    pub(crate) radius: f32,
    /// Invalid without contact.
    pub(crate) contact_body: BodyID,
    pub(crate) contact_sub_shape: SubShapeID,
    /// What `mContactBody != nullptr` is in C++: false after a restore, true after a collision test.
    pub(crate) is_contact_body_valid: bool,
    pub(crate) suspension_length: f32,
    pub(crate) contact_position: RVec3,
    pub(crate) contact_point_velocity: Vec3,
    pub(crate) contact_normal: Vec3,
    pub(crate) contact_longitudinal: Vec3,
    pub(crate) contact_lateral: Vec3,
    pub(crate) axle_plane_constant: Real,
    pub(crate) anti_roll_bar_impulse: f32,
    pub(crate) steer_angle: f32,
    pub(crate) angular_velocity: f32,
    pub(crate) angle: f32,
    pub(crate) suspension_part: AxisConstraintPart,
    pub(crate) suspension_max_up_part: AxisConstraintPart,
    pub(crate) longitudinal_part: AxisConstraintPart,
    pub(crate) lateral_part: AxisConstraintPart,
    /// The vehicle body and the contact body, from the setup of the velocity constraint.
    pub(crate) solver_bodies: SolverBodies,
}

impl Wheel {
    /// A wheel without contact and with the suspension at its maximum.
    pub fn new(settings: Arc<dyn WheelSettings>) -> Self {
        let s = settings.base();
        debug_assert!(s.suspension_direction.is_normalized(1.0e-6) && s.steering_axis.is_normalized(1.0e-6));
        debug_assert!(s.wheel_forward.is_normalized(1.0e-6) && s.wheel_up.is_normalized(1.0e-6));
        debug_assert!(s.suspension_min_length >= 0.0 && s.suspension_max_length >= s.suspension_min_length);
        debug_assert!(s.suspension_preload_length >= 0.0 && s.radius > 0.0 && s.width >= 0.0);
        debug_assert!(s.suspension_spring.frequency > 0.0 && s.suspension_spring.damping >= 0.0);
        Self {
            suspension_length: s.suspension_max_length,
            radius: s.radius,
            settings,
            contact_body: BodyID::INVALID,
            contact_sub_shape: Default::default(),
            is_contact_body_valid: false,
            contact_position: RVec3::zero(),
            contact_point_velocity: Vec3::zero(),
            contact_normal: Vec3::zero(),
            contact_longitudinal: Vec3::zero(),
            contact_lateral: Vec3::zero(),
            axle_plane_constant: 0.0,
            anti_roll_bar_impulse: 0.0,
            steer_angle: 0.0,
            angular_velocity: 0.0,
            angle: 0.0,
            suspension_part: Default::default(),
            suspension_max_up_part: Default::default(),
            longitudinal_part: Default::default(),
            lateral_part: Default::default(),
            solver_bodies: Default::default(),
        }
    }

    /// The settings.
    pub fn get_settings(&self) -> &Arc<dyn WheelSettings> {
        &self.settings
    }

    /// In rad/s; positive moves the vehicle forward.
    pub fn get_angular_velocity(&self) -> f32 {
        self.angular_velocity
    }

    /// See [`get_angular_velocity`](Self::get_angular_velocity).
    pub fn set_angular_velocity(&mut self, angular_velocity: f32) {
        self.angular_velocity = angular_velocity;
    }

    /// In radians, from 0 to 2 pi.
    pub fn get_rotation_angle(&self) -> f32 {
        self.angle
    }

    /// See [`get_rotation_angle`](Self::get_rotation_angle).
    pub fn set_rotation_angle(&mut self, angle: f32) {
        self.angle = angle;
    }

    /// In radians, from -pi to pi; positive is to the left.
    pub fn get_steer_angle(&self) -> f32 {
        self.steer_angle
    }

    /// See [`get_steer_angle`](Self::get_steer_angle).
    pub fn set_steer_angle(&mut self, angle: f32) {
        self.steer_angle = angle;
    }

    /// If the wheel touches a body.
    pub fn has_contact(&self) -> bool {
        !self.contact_body.is_invalid()
    }

    /// The body that the wheel touches, or an invalid ID.
    pub fn get_contact_body_id(&self) -> BodyID {
        self.contact_body
    }

    /// The part of its shape.
    pub fn get_contact_sub_shape_id(&self) -> SubShapeID {
        self.contact_sub_shape
    }

    /// The contact point in world space.
    pub fn get_contact_position(&self) -> RVec3 {
        debug_assert!(self.has_contact());
        self.contact_position
    }

    /// The velocity of the ground at the contact, in world space.
    pub fn get_contact_point_velocity(&self) -> Vec3 {
        debug_assert!(self.has_contact());
        self.contact_point_velocity
    }

    /// The contact normal in world space.
    pub fn get_contact_normal(&self) -> Vec3 {
        debug_assert!(self.has_contact());
        self.contact_normal
    }

    /// The direction of the wheel along the ground, in world space.
    pub fn get_contact_longitudinal(&self) -> Vec3 {
        debug_assert!(self.has_contact());
        self.contact_longitudinal
    }

    /// The sideways direction, in world space.
    pub fn get_contact_lateral(&self) -> Vec3 {
        debug_assert!(self.has_contact());
        self.contact_lateral
    }

    /// The length of the suspension (m).
    pub fn get_suspension_length(&self) -> f32 {
        self.suspension_length
    }

    /// If the suspension hit its upper limit.
    pub fn has_hit_hard_point(&self) -> bool {
        self.suspension_max_up_part.is_active()
    }

    /// The impulse of the suspension (N s).
    pub fn get_suspension_lambda(&self) -> f32 {
        self.suspension_part.get_total_lambda() + self.suspension_max_up_part.get_total_lambda()
    }

    /// The impulse along the wheel (N s).
    pub fn get_longitudinal_lambda(&self) -> f32 {
        self.longitudinal_part.get_total_lambda()
    }

    /// The sideways impulse (N s).
    pub fn get_lateral_lambda(&self) -> f32 {
        self.lateral_part.get_total_lambda()
    }

    /// For a controller: applies an impulse along the wheel. Does nothing without contact.
    pub fn solve_longitudinal_constraint_part(&mut self, bodies: Bodies, min_impulse: f32, max_impulse: f32) -> bool {
        let mut chassis = self.solver_bodies.load_body(bodies.arrays(), 0);
        self.solve_longitudinal_with_chassis(bodies, &mut chassis, min_impulse, max_impulse)
    }

    /// As [`solve_longitudinal_constraint_part`](Self::solve_longitudinal_constraint_part), see
    /// `SolverBodies::load_with`.
    pub(crate) fn solve_longitudinal_with_chassis(
        &mut self,
        bodies: Bodies,
        chassis: &mut [Lanes; 2],
        min_impulse: f32,
        max_impulse: f32,
    ) -> bool {
        if !self.is_contact_body_valid {
            return false;
        }
        let velocities = &mut self.solver_bodies.load_with(bodies, *chassis);
        let axis = -self.contact_longitudinal;
        let applied = self.longitudinal_part.solve_velocity_constraint(velocities, axis, min_impulse, max_impulse);
        velocities.store_all(bodies);
        *chassis = velocities.body_0();
        applied
    }

    /// For a controller: applies a sideways impulse. Does nothing without contact.
    pub fn solve_lateral_constraint_part(&mut self, bodies: Bodies, min_impulse: f32, max_impulse: f32) -> bool {
        let mut chassis = self.solver_bodies.load_body(bodies.arrays(), 0);
        self.solve_lateral_with_chassis(bodies, &mut chassis, min_impulse, max_impulse)
    }

    /// As [`solve_lateral_constraint_part`](Self::solve_lateral_constraint_part), see `SolverBodies::load_with`.
    pub(crate) fn solve_lateral_with_chassis(
        &mut self,
        bodies: Bodies,
        chassis: &mut [Lanes; 2],
        min_impulse: f32,
        max_impulse: f32,
    ) -> bool {
        if !self.is_contact_body_valid {
            return false;
        }
        let velocities = &mut self.solver_bodies.load_with(bodies, *chassis);
        let axis = -self.contact_lateral;
        let applied = self.lateral_part.solve_velocity_constraint(velocities, axis, min_impulse, max_impulse);
        velocities.store_all(bodies);
        *chassis = velocities.body_0();
        applied
    }
}
