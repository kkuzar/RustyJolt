// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `MotorcycleController.h`.

use crate::*;
use rustyjolt_math::{Mat44, Quat, Vec3, acos, asin, degrees_to_radians, sign, std_max, std_min, tan};
use rustyjolt_stream::{BinaryState, SerializableObject, StreamIn, rtti};
use std::io::{Result, Write};
use std::ops::{Deref, DerefMut};
use std::sync::Arc;

/// The settings of a [`MotorcycleController`]: a two wheeled vehicle with a spring that balances it.
#[derive(Clone, Debug)]
pub struct MotorcycleControllerSettings {
    /// The settings of the wheeled vehicle. C++ derives from them.
    pub base: WheeledVehicleControllerSettings,
    /// How far the motorcycle can lean in turns (rad).
    pub max_lean_angle: f32,
    /// The spring constant of the lean spring.
    pub lean_spring_constant: f32,
    /// The damping constant of the lean spring.
    pub lean_spring_damping: f32,
    /// The lean spring also applies this coefficient times the integral of the delta angle over time, which makes it a
    /// PID controller.
    pub lean_spring_integration_coefficient: f32,
    /// How fast that integral decays when the wheels do not touch the floor: `new = e^(-decay * t) * old`.
    pub lean_spring_integration_coefficient_decay: f32,
    /// How much the lean angle is smoothed, from 0 (none) to 1 (it never changes). Depends on the frame rate:
    /// `factor * previous + (1 - factor) * current`.
    pub lean_smoothing_factor: f32,
}

impl Default for MotorcycleControllerSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            max_lean_angle: degrees_to_radians(45.0),
            lean_spring_constant: 5000.0,
            lean_spring_damping: 1000.0,
            lean_spring_integration_coefficient: 0.0,
            lean_spring_integration_coefficient_decay: 4.0,
            lean_smoothing_factor: 0.8,
        }
    }
}

rtti!(MotorcycleControllerSettings, "MotorcycleControllerSettings": dyn VehicleControllerSettings {
    ..base,
    "mMaxLeanAngle": max_lean_angle,
    "mLeanSpringConstant": lean_spring_constant,
    "mLeanSpringDamping": lean_spring_damping,
    "mLeanSpringIntegrationCoefficient": lean_spring_integration_coefficient,
    "mLeanSpringIntegrationCoefficientDecay": lean_spring_integration_coefficient_decay,
    "mLeanSmoothingFactor": lean_smoothing_factor,
});

impl VehicleControllerSettings for MotorcycleControllerSettings {
    fn construct_controller(
        &self,
        wheels: &[Arc<dyn WheelSettings>],
    ) -> std::result::Result<Box<dyn VehicleController>, VehicleError> {
        Ok(Box::new(MotorcycleController {
            wheeled: WheeledVehicleController::new(&self.base, wheels)?,
            enable_lean_controller: true,
            enable_lean_steering_limit: true,
            max_lean_angle: self.max_lean_angle,
            lean_spring_constant: self.lean_spring_constant,
            lean_spring_damping: self.lean_spring_damping,
            lean_spring_integration_coefficient: self.lean_spring_integration_coefficient,
            lean_spring_integration_coefficient_decay: self.lean_spring_integration_coefficient_decay,
            lean_smoothing_factor: self.lean_smoothing_factor,
            target_lean: Vec3::zero(),
            lean_spring_integrated_delta_angle: 0.0,
            applied_impulse: 0.0,
        }))
    }

    fn save_binary_state(&self, mut stream: &mut dyn Write) -> Result<()> {
        self.get_rtti().get_hash().save_binary_state(&mut stream)?;
        self.base.save_values(stream)?;
        self.max_lean_angle.save_binary_state(&mut stream)?;
        self.lean_spring_constant.save_binary_state(&mut stream)?;
        self.lean_spring_damping.save_binary_state(&mut stream)?;
        self.lean_spring_integration_coefficient.save_binary_state(&mut stream)?;
        self.lean_spring_integration_coefficient_decay.save_binary_state(&mut stream)?;
        self.lean_smoothing_factor.save_binary_state(&mut stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        self.max_lean_angle.restore_binary_state(stream)?;
        self.lean_spring_constant.restore_binary_state(stream)?;
        self.lean_spring_damping.restore_binary_state(stream)?;
        self.lean_spring_integration_coefficient.restore_binary_state(stream)?;
        self.lean_spring_integration_coefficient_decay.restore_binary_state(stream)?;
        self.lean_smoothing_factor.restore_binary_state(stream)
    }
}

/// A [`WheeledVehicleController`] that balances a two wheeled vehicle. It has all functions of the wheeled controller.
///
/// Unlike the C++ cast, `get_controller_as::<WheeledVehicleController>` gives `None` for a motorcycle. Ask for a
/// `MotorcycleController`: it derefs to its wheeled controller.
/// To swap the wheeled controllers of two motorcycles with `mem::swap` is not supported.
pub struct MotorcycleController {
    wheeled: WheeledVehicleController,
    enable_lean_controller: bool,
    enable_lean_steering_limit: bool,
    max_lean_angle: f32,
    lean_spring_constant: f32,
    lean_spring_damping: f32,
    lean_spring_integration_coefficient: f32,
    lean_spring_integration_coefficient_decay: f32,
    lean_smoothing_factor: f32,
    /// The direction that up of the motorcycle should have, in world space.
    target_lean: Vec3,
    /// The integral of the delta angle of the lean spring. C++ does not save it in the state, so neither does this.
    lean_spring_integrated_delta_angle: f32,
    /// The angular impulse of the lean spring in this step.
    applied_impulse: f32,
}

impl Deref for MotorcycleController {
    type Target = WheeledVehicleController;

    fn deref(&self) -> &WheeledVehicleController {
        &self.wheeled
    }
}

impl DerefMut for MotorcycleController {
    fn deref_mut(&mut self) -> &mut WheeledVehicleController {
        &mut self.wheeled
    }
}

impl MotorcycleController {
    /// The distance along forward between the front and the back wheels, with the suspension fully extended, or at the
    /// suspension force points where those are enabled.
    pub fn get_wheel_base(&self, vehicle: &Vehicle) -> f32 {
        let (mut low, mut high) = (f32::MAX, -f32::MAX);
        for wheel in vehicle.get_wheels() {
            let s = wheel.get_settings().base();
            let force_point = if s.enable_suspension_force_point {
                s.suspension_force_point
            } else {
                s.position + s.suspension_direction * s.suspension_max_length
            };
            let value = force_point.dot(vehicle.get_local_forward());
            low = std_min(low, value);
            high = std_max(high, value);
        }
        high - low
    }

    /// Without the lean spring the motorcycle can fall over.
    pub fn enable_lean_controller(&mut self, enable: bool) {
        self.enable_lean_controller = enable;
    }

    /// See [`enable_lean_controller`](Self::enable_lean_controller).
    pub fn is_lean_controller_enabled(&self) -> bool {
        self.enable_lean_controller
    }

    /// The limit, on by default, keeps the steering angle small enough for the speed, so that the motorcycle does not
    /// topple over.
    pub fn enable_lean_steering_limit(&mut self, enable: bool) {
        self.enable_lean_steering_limit = enable;
    }

    /// See [`enable_lean_steering_limit`](Self::enable_lean_steering_limit).
    pub fn is_lean_steering_limit_enabled(&self) -> bool {
        self.enable_lean_steering_limit
    }

    /// See [`MotorcycleControllerSettings::lean_spring_constant`].
    pub fn set_lean_spring_constant(&mut self, constant: f32) {
        self.lean_spring_constant = constant;
    }

    /// See [`MotorcycleControllerSettings::lean_spring_constant`].
    pub fn get_lean_spring_constant(&self) -> f32 {
        self.lean_spring_constant
    }

    /// See [`MotorcycleControllerSettings::lean_spring_damping`].
    pub fn set_lean_spring_damping(&mut self, damping: f32) {
        self.lean_spring_damping = damping;
    }

    /// See [`MotorcycleControllerSettings::lean_spring_damping`].
    pub fn get_lean_spring_damping(&self) -> f32 {
        self.lean_spring_damping
    }

    /// See [`MotorcycleControllerSettings::lean_spring_integration_coefficient`].
    pub fn set_lean_spring_integration_coefficient(&mut self, coefficient: f32) {
        self.lean_spring_integration_coefficient = coefficient;
    }

    /// See [`MotorcycleControllerSettings::lean_spring_integration_coefficient`].
    pub fn get_lean_spring_integration_coefficient(&self) -> f32 {
        self.lean_spring_integration_coefficient
    }

    /// See [`MotorcycleControllerSettings::lean_spring_integration_coefficient_decay`].
    pub fn set_lean_spring_integration_coefficient_decay(&mut self, decay: f32) {
        self.lean_spring_integration_coefficient_decay = decay;
    }

    /// See [`MotorcycleControllerSettings::lean_spring_integration_coefficient_decay`].
    pub fn get_lean_spring_integration_coefficient_decay(&self) -> f32 {
        self.lean_spring_integration_coefficient_decay
    }

    /// See [`MotorcycleControllerSettings::lean_smoothing_factor`].
    pub fn set_lean_smoothing_factor(&mut self, factor: f32) {
        self.lean_smoothing_factor = factor;
    }

    /// See [`MotorcycleControllerSettings::lean_smoothing_factor`].
    pub fn get_lean_smoothing_factor(&self) -> f32 {
        self.lean_smoothing_factor
    }

    /// The angle from `up` to the target lean around `forward`.
    fn delta_angle(&self, up: Vec3, forward: Vec3) -> f32 {
        -sign(self.target_lean.cross(up).dot(forward)) * acos(self.target_lean.dot(up))
    }
}

impl VehicleController for MotorcycleController {
    fn get_settings(&self, _vehicle: &Vehicle) -> Arc<dyn VehicleControllerSettings> {
        Arc::new(MotorcycleControllerSettings {
            base: self.wheeled.to_settings(),
            max_lean_angle: self.max_lean_angle,
            lean_spring_constant: self.lean_spring_constant,
            lean_spring_damping: self.lean_spring_damping,
            lean_spring_integration_coefficient: self.lean_spring_integration_coefficient,
            lean_spring_integration_coefficient_decay: self.lean_spring_integration_coefficient_decay,
            lean_smoothing_factor: self.lean_smoothing_factor,
        })
    }

    fn allow_sleep(&self) -> bool {
        self.wheeled.allow_sleep()
    }

    fn pre_collide(&mut self, vehicle: &mut Vehicle, context: &StepListenerContext, delta_time: f32) {
        self.wheeled.pre_collide(vehicle, context, delta_time);

        let Some(body) = context.step.body(vehicle.get_vehicle_body()) else { return };
        let forward = body.get_rotation() * vehicle.get_local_forward();
        let wheel_base = self.get_wheel_base(vehicle);
        let world_up = vehicle.get_world_up();

        if self.enable_lean_controller {
            // The direction of the total impulse of the ground on the wheels
            let mut target_lean = Vec3::zero();
            for wheel in vehicle.get_wheels().iter().filter(|wheel| wheel.has_contact()) {
                target_lean += wheel.get_contact_normal() * wheel.get_suspension_lambda()
                    + wheel.get_contact_lateral() * wheel.get_lateral_lambda();
            }
            let target_lean = target_lean.normalized_or(world_up);

            // Smoothed, without jitter
            self.target_lean =
                self.lean_smoothing_factor * self.target_lean + (1.0 - self.lean_smoothing_factor) * target_lean;

            // Only sideways
            self.target_lean -= forward * self.target_lean.dot(forward);
            self.target_lean = self.target_lean.normalized_or(world_up);

            // At most the maximum lean angle
            let adjusted_world_up = (world_up - forward * world_up.dot(forward)).normalized_or(world_up);
            let angle = self.delta_angle(adjusted_world_up, forward);
            if angle.abs() > self.max_lean_angle {
                self.target_lean = Quat::rotation(forward, sign(angle) * self.max_lean_angle) * adjusted_world_up;
            }

            let up = body.get_rotation() * vehicle.get_local_up();
            self.lean_spring_integrated_delta_angle += self.delta_angle(up, forward) * delta_time;
        } else {
            self.target_lean = world_up;
            self.lean_spring_integrated_delta_angle = 0.0;
        }

        // The largest steering angle for the largest lean angle, see
        // https://en.wikipedia.org/wiki/Bicycle_and_motorcycle_dynamics#Leaning and #Turning:
        // LeanAngle = Atan(Velocity^2 / (Gravity * TurnRadius)), TurnRadius = WheelBase / (Sin(Steer) * Cos(Caster)).
        // The caster angle differs per wheel, so this is only a part.
        let gravity = if vehicle.is_gravity_overridden() { vehicle.get_gravity_override() } else { context.gravity };
        let max_steer_angle_factor = wheel_base * tan(self.max_lean_angle) * gravity.length();

        let velocity = body.get_linear_velocity().dot(forward);
        let velocity_sq = velocity * velocity;

        let steer_strength = self.wheeled.right_input.abs();
        let steer_sign = -sign(self.wheeled.right_input);

        let up = vehicle.get_local_up();
        for (wheel, wv) in vehicle.get_wheels_mut().iter_mut().zip(self.wheeled.get_wheels()) {
            let settings = wv.get_settings();
            if settings.max_steer_angle != 0.0 {
                // Between the steering axis and up
                let cos_caster_angle = settings.base.steering_axis.dot(up);
                let mut steer_angle = steer_strength * settings.max_steer_angle;
                if self.enable_lean_steering_limit && velocity_sq > 1.0e-6 && cos_caster_angle > 1.0e-6 {
                    let max_steer_angle = asin(max_steer_angle_factor / (velocity_sq * cos_caster_angle));
                    steer_angle = std_min(steer_angle, max_steer_angle);
                }
                wheel.set_steer_angle(steer_sign * steer_angle);
            }
        }

        self.applied_impulse = 0.0;
    }

    fn post_collide(&mut self, vehicle: &mut Vehicle, context: &StepListenerContext, delta_time: f32) {
        self.wheeled.post_collide(vehicle, context, delta_time);
    }

    fn solve_longitudinal_and_lateral_constraints(
        &mut self,
        vehicle: &mut Vehicle,
        bodies: Bodies,
        delta_time: f32,
    ) -> bool {
        let mut impulse = self.wheeled.solve_longitudinal_and_lateral_constraints(vehicle, bodies, delta_time);
        if !self.enable_lean_controller {
            return impulse;
        }

        // A lean impulse only with all wheels on the ground, else the motorcycle easily spins out
        if vehicle.get_wheels().iter().any(|wheel| !wheel.has_contact() || wheel.get_suspension_lambda() <= 0.0) {
            // No torque in this step: decay the integral, with the first order of e^(-decay * dt)
            self.lean_spring_integrated_delta_angle *=
                std_max(0.0, 1.0 - self.lean_spring_integration_coefficient_decay * delta_time);
            return impulse;
        }
        let Some(body) = bodies.try_get(vehicle.get_vehicle_body()) else { return impulse };
        let body = bodies.get_step(body.get_id().get_index());

        let forward = body.get_rotation() * vehicle.get_local_forward();
        let up = body.get_rotation() * vehicle.get_local_up();

        let d_angle = self.delta_angle(up, forward);
        let ddt_angle = body.get_angular_velocity().dot(forward);
        let total_impulse = (self.lean_spring_constant * d_angle - self.lean_spring_damping * ddt_angle
            + self.lean_spring_integration_coefficient * self.lean_spring_integrated_delta_angle)
            * delta_time;

        let old_w = body.get_angular_velocity();

        // What was not applied before. As `Body::AddAngularImpulse`, but C++ only asserts that the body is dynamic: a
        // release build changes a kinematic body too, and `add_angular_impulse` cannot
        let delta_impulse = total_impulse - self.applied_impulse;
        let inertia = body.get_inertia();
        let rotation = Mat44::rotation(body.get_rotation() * inertia.get_rotation());
        let change = rotation.multiply_3x3(
            inertia.get_inverse_diagonal()
                * rotation.multiply_3x3_transposed(body.lock_angular(delta_impulse * forward)),
        );
        body.set_angular_velocity_clamped(old_w + change);
        self.applied_impulse = total_impulse;

        // Cancel the average velocity change that this gives the wheels, weighted with their contact forces
        let dw = body.get_angular_velocity() - old_w;
        let mut linear_acceleration = Vec3::zero();
        let mut total_lambda = 0.0;
        for wheel in vehicle.get_wheels() {
            let lambda = wheel.get_suspension_lambda();
            total_lambda += lambda;
            #[cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`
            let r = Vec3::from(wheel.get_contact_position() - body.get_center_of_mass_position());
            linear_acceleration += lambda * dw.cross(r);
        }
        let inverse_mass = body.get_inverse_mass_unchecked();
        let linear_impulse = -linear_acceleration / (total_lambda * inverse_mass);
        body.set_linear_velocity_clamped(body.get_linear_velocity() + linear_impulse * inverse_mass);

        impulse |= delta_impulse != 0.0;
        impulse
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.wheeled.save_state(stream)?;
        self.target_lean.save_binary_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.wheeled.restore_state(stream)?;
        self.target_lean.restore_binary_state(&mut StreamIn::without_factory(stream))
    }

    #[cfg(feature = "debug-renderer")]
    fn draw(&self, renderer: &dyn rustyjolt_debug::DebugRenderer, vehicle: &Vehicle, body: BodyRef, size: f32) {
        self.wheeled.draw_wheeled(renderer, vehicle, body, size);
        super::draw::draw_lean(renderer, vehicle, body, self.target_lean);
    }
}
