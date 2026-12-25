// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `WheeledVehicleController.h`.

use crate::*;
use rustyjolt_math::{
    DynMatrix, JPH_PI, acos, clamp, degrees_to_radians, gaussian_elimination, radians_to_degrees, sign, std_max,
    std_min,
};
use rustyjolt_stream::{BinaryState, LinearCurve, SerializableObject, StreamIn, dynamic_cast, rtti};
use std::io::{Result, Write};
use std::sync::Arc;

/// The settings of a wheel of a [`WheeledVehicleController`].
#[derive(Clone, Debug)]
pub struct WheelSettingsWV {
    /// The values that all wheels have.
    pub base: WheelSettingsBase,
    /// The moment of inertia (kg m^2), 0.5 * M * R^2 for a cylinder.
    pub inertia: f32,
    /// dw/dt = -c * w. Zero or positive, usually close to 0.
    pub angular_damping: f32,
    /// How far this wheel can steer (rad).
    pub max_steer_angle: f32,
    /// The friction along the tire (y) over the slip ratio `|w * r - v| / |v|` (x).
    pub longitudinal_friction: LinearCurve,
    /// The sideways friction (y) over the slip angle in degrees (x).
    pub lateral_friction: LinearCurve,
    /// The largest torque of the brakes (Nm).
    pub max_brake_torque: f32,
    /// The largest torque of the hand brake (Nm).
    pub max_hand_brake_torque: f32,
}

impl Default for WheelSettingsWV {
    fn default() -> Self {
        let curve = |points: [(f32, f32); 3]| {
            let mut curve = LinearCurve::default();
            points.iter().for_each(|&(x, y)| curve.add_point(x, y));
            curve
        };
        Self {
            base: Default::default(),
            inertia: 0.9,
            angular_damping: 0.2,
            max_steer_angle: degrees_to_radians(70.0),
            longitudinal_friction: curve([(0.0, 0.0), (0.06, 1.2), (0.2, 1.0)]),
            lateral_friction: curve([(0.0, 0.0), (3.0, 1.2), (20.0, 1.0)]),
            max_brake_torque: 1500.0,
            max_hand_brake_torque: 4000.0,
        }
    }
}

rtti!(WheelSettingsWV, "WheelSettingsWV": dyn WheelSettings {
    ..base,
    "mInertia": inertia,
    "mAngularDamping": angular_damping,
    "mMaxSteerAngle": max_steer_angle,
    "mLongitudinalFriction": longitudinal_friction,
    "mLateralFriction": lateral_friction,
    "mMaxBrakeTorque": max_brake_torque,
    "mMaxHandBrakeTorque": max_hand_brake_torque,
});

impl WheelSettings for WheelSettingsWV {
    fn base(&self) -> &WheelSettingsBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut WheelSettingsBase {
        &mut self.base
    }

    fn save_binary_state(&self, mut stream: &mut dyn Write) -> Result<()> {
        WheelSettings::save_binary_state(&self.base, stream)?;
        self.inertia.save_binary_state(&mut stream)?;
        self.angular_damping.save_binary_state(&mut stream)?;
        self.max_steer_angle.save_binary_state(&mut stream)?;
        self.longitudinal_friction.save_binary_state(&mut stream)?;
        self.lateral_friction.save_binary_state(&mut stream)?;
        self.max_brake_torque.save_binary_state(&mut stream)?;
        self.max_hand_brake_torque.save_binary_state(&mut stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        WheelSettings::restore_binary_state(&mut self.base, stream)?;
        self.inertia.restore_binary_state(stream)?;
        self.angular_damping.restore_binary_state(stream)?;
        self.max_steer_angle.restore_binary_state(stream)?;
        self.longitudinal_friction.restore_binary_state(stream)?;
        self.lateral_friction.restore_binary_state(stream)?;
        self.max_brake_torque.restore_binary_state(stream)?;
        self.max_hand_brake_torque.restore_binary_state(stream)
    }
}

/// What a [`WheeledVehicleController`] has for each wheel, with the same index as the [`Wheel`] of the vehicle.
pub struct WheelWV {
    settings: Arc<WheelSettingsWV>,
    /// The velocity of the wheel relative to the ground, as a fraction of the velocity of the ground.
    pub longitudinal_slip: f32,
    /// The angle (rad) between the velocity relative to the ground and the direction of the tire.
    pub lateral_slip: f32,
    /// The friction along the wheel, of tire and ground together.
    pub combined_longitudinal_friction: f32,
    /// The sideways friction, of tire and ground together.
    pub combined_lateral_friction: f32,
    /// The impulse that the brakes can apply to the ground, without friction.
    pub brake_impulse: f32,
    /// Only between the two loops of the solver.
    max_lateral_impulse: f32,
}

impl WheelWV {
    fn new(settings: Arc<WheelSettingsWV>) -> Self {
        debug_assert!(settings.inertia >= 0.0);
        debug_assert!(settings.angular_damping >= 0.0);
        debug_assert!(settings.max_steer_angle.abs() <= 0.5 * JPH_PI);
        debug_assert!(settings.max_brake_torque >= 0.0);
        debug_assert!(settings.max_hand_brake_torque >= 0.0);
        Self {
            settings,
            longitudinal_slip: 0.0,
            lateral_slip: 0.0,
            combined_longitudinal_friction: 0.0,
            combined_lateral_friction: 0.0,
            brake_impulse: 0.0,
            max_lateral_impulse: 0.0,
        }
    }

    /// The settings.
    pub fn get_settings(&self) -> &Arc<WheelSettingsWV> {
        &self.settings
    }

    /// Damps and turns the wheel and finds its slip and friction.
    fn update(&mut self, wheel_index: usize, delta_time: f32, vehicle: &mut Vehicle, context: &StepListenerContext) {
        let body = context.step.body(vehicle.body);
        let wheel = &mut vehicle.wheels[wheel_index];
        let settings = &self.settings;

        // dw/dt = -c * w, with the first terms of the Taylor series of e^(-c * dt)
        wheel.angular_velocity *= std_max(0.0, 1.0 - settings.angular_damping * delta_time);
        wheel.angle = (wheel.angle + wheel.angular_velocity * delta_time) % (2.0 * JPH_PI);

        let contact = wheel.is_contact_body_valid.then(|| context.step.body(wheel.contact_body)).flatten();
        let (Some(body), Some(contact)) = (body, contact) else {
            self.longitudinal_slip = 0.0;
            self.lateral_slip = 0.0;
            self.combined_longitudinal_friction = 0.0;
            self.combined_lateral_friction = 0.0;
            return;
        };

        // The velocity between the contact point of the wheel and the floor, without the part along the normal
        let mut relative_velocity = body.get_point_velocity(wheel.contact_position) - wheel.contact_point_velocity;
        relative_velocity -= wheel.contact_normal.dot(relative_velocity) * wheel.contact_normal;
        let longitudinal_velocity = relative_velocity.dot(wheel.contact_longitudinal);

        // No division by zero
        let denominator = sign(longitudinal_velocity) * std_max(1.0e-3, longitudinal_velocity.abs());
        self.longitudinal_slip =
            ((wheel.angular_velocity * settings.base.radius - longitudinal_velocity) / denominator).abs();
        let mut longitudinal_friction = settings.longitudinal_friction.get_value(self.longitudinal_slip);

        let length = relative_velocity.length();
        self.lateral_slip = if length < 1.0e-3 { 0.0 } else { acos(longitudinal_velocity.abs() / length) };
        let mut lateral_friction = settings.lateral_friction.get_value(radians_to_degrees(self.lateral_slip));

        let sub_shape = wheel.contact_sub_shape;
        vehicle.combine_friction(
            wheel_index as u32,
            &mut longitudinal_friction,
            &mut lateral_friction,
            contact,
            sub_shape,
        );
        self.combined_longitudinal_friction = longitudinal_friction;
        self.combined_lateral_friction = lateral_friction;
    }
}

/// The settings of a [`WheeledVehicleController`], a vehicle with regular wheels.
#[derive(Clone, Debug)]
pub struct WheeledVehicleControllerSettings {
    /// The engine.
    pub engine: VehicleEngineSettings,
    /// The gear box.
    pub transmission: VehicleTransmissionSettings,
    /// The differentials.
    pub differentials: Vec<VehicleDifferentialSettings>,
    /// The largest ratio between the average wheel speeds of two differentials, measured at the clutch. When it is
    /// exceeded all torque goes to the slowest one. Larger than 1; `f32::MAX` is an open differential.
    pub differential_limited_slip_ratio: f32,
}

impl Default for WheeledVehicleControllerSettings {
    fn default() -> Self {
        Self {
            engine: Default::default(),
            transmission: Default::default(),
            differentials: Vec::new(),
            differential_limited_slip_ratio: 1.4,
        }
    }
}

rtti!(WheeledVehicleControllerSettings, "WheeledVehicleControllerSettings": dyn VehicleControllerSettings {
    "mEngine": engine,
    "mTransmission": transmission,
    "mDifferentials": differentials,
    "mDifferentialLimitedSlipRatio": differential_limited_slip_ratio,
});

impl WheeledVehicleControllerSettings {
    /// The binary state without the hash of the class.
    pub(crate) fn save_values(&self, mut stream: &mut dyn Write) -> Result<()> {
        self.engine.save_binary_state(&mut stream)?;
        self.transmission.save_binary_state(&mut stream)?;
        self.differentials.save_binary_state(&mut stream)?;
        self.differential_limited_slip_ratio.save_binary_state(&mut stream)
    }
}

impl VehicleControllerSettings for WheeledVehicleControllerSettings {
    fn construct_controller(
        &self,
        wheels: &[Arc<dyn WheelSettings>],
    ) -> std::result::Result<Box<dyn VehicleController>, VehicleError> {
        Ok(Box::new(WheeledVehicleController::new(self, wheels)?))
    }

    fn save_binary_state(&self, mut stream: &mut dyn Write) -> Result<()> {
        self.get_rtti().get_hash().save_binary_state(&mut stream)?;
        self.save_values(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.engine.restore_binary_state(stream)?;
        self.transmission.restore_binary_state(stream)?;
        self.differentials.restore_binary_state(stream)?;
        self.differential_limited_slip_ratio.restore_binary_state(stream)
    }
}

/// The largest impulses of a tire: the wheel index, the longitudinal and the lateral impulse, which it sets, the impulse
/// of the suspension, the longitudinal and lateral friction, the longitudinal and lateral slip and the delta time. C++
/// calls it `TireMaxImpulseCallback`.
pub type TireMaxImpulseCallback = dyn FnMut(u32, &mut f32, &mut f32, f32, f32, f32, f32, f32, f32) + Send;

/// A differential with wheels, in [`WheeledVehicleController::post_collide`].
struct DrivenDifferential {
    differential: VehicleDifferentialSettings,
    angular_velocity: f32,
    torque_ratio: f32,
    temp_torque_factor: f32,
}

/// A wheel that the engine drives.
struct DrivenWheel {
    wheel: usize,
    clutch_to_wheel_ratio: f32,
    clutch_to_wheel_torque_ratio: f32,
    estimated_angular_impulse: f32,
}

/// Drives a vehicle with regular wheels: engine, gear box, differentials and tire friction.
pub struct WheeledVehicleController {
    wheels: Vec<WheelWV>,
    pub(crate) forward_input: f32,
    pub(crate) right_input: f32,
    pub(crate) brake_input: f32,
    pub(crate) hand_brake_input: f32,
    engine: VehicleEngine,
    transmission: VehicleTransmission,
    differentials: Vec<VehicleDifferentialSettings>,
    differential_limited_slip_ratio: f32,
    previous_delta_time: f32,
    tire_max_impulse_callback: Box<TireMaxImpulseCallback>,
    #[cfg(feature = "debug-renderer")]
    pub(super) rpm_meter: super::draw::RPMMeter,
}

impl WheeledVehicleController {
    /// The controller of a vehicle with these wheels, which must be [`WheelSettingsWV`].
    pub(crate) fn new(
        settings: &WheeledVehicleControllerSettings,
        wheels: &[Arc<dyn WheelSettings>],
    ) -> std::result::Result<Self, VehicleError> {
        let mut engine = VehicleEngine::new(settings.engine.clone());
        debug_assert!(engine.min_rpm >= 0.0 && engine.min_rpm <= engine.max_rpm);
        engine.set_current_rpm(engine.min_rpm);

        let t = &settings.transmission;
        debug_assert!(t.gear_ratios.iter().all(|&ratio| ratio > 0.0));
        debug_assert!(t.reverse_gear_ratios.iter().all(|&ratio| ratio < 0.0));
        debug_assert!(t.switch_time >= 0.0 && t.shift_down_rpm > 0.0);
        debug_assert!(t.mode != ETransmissionMode::Auto || t.shift_up_rpm < engine.max_rpm);
        debug_assert!(t.shift_up_rpm > t.shift_down_rpm && t.clutch_strength > 0.0);

        let num_wheels = wheels.len() as i32;
        for (i, d) in (0..).zip(&settings.differentials) {
            if [d.left_wheel, d.right_wheel].iter().any(|&wheel| wheel < -1 || wheel >= num_wheels) {
                return Err(VehicleError::Differential(i));
            }
            debug_assert!(d.differential_ratio > 0.0);
            debug_assert!(d.left_right_split >= 0.0 && d.left_right_split <= 1.0);
            debug_assert!(d.engine_torque_ratio >= 0.0 && d.limited_slip_ratio > 1.0);
        }
        debug_assert!(settings.differential_limited_slip_ratio > 1.0);

        let wheels = (0..)
            .zip(wheels)
            .map(|(i, wheel)| dynamic_cast(wheel.clone().as_object()).map(WheelWV::new).ok_or(VehicleError::Wheel(i)))
            .collect::<std::result::Result<_, _>>()?;

        Ok(Self {
            wheels,
            forward_input: 0.0,
            right_input: 0.0,
            brake_input: 0.0,
            hand_brake_input: 0.0,
            engine,
            transmission: VehicleTransmission::new(settings.transmission.clone()),
            differentials: settings.differentials.clone(),
            differential_limited_slip_ratio: settings.differential_limited_slip_ratio,
            previous_delta_time: 0.0,
            #[cfg(feature = "debug-renderer")]
            rpm_meter: Default::default(),
            tire_max_impulse_callback: Box::new(
                |_, longitudinal, lateral, suspension, friction1, friction2, _, _, _| {
                    *longitudinal = friction1 * suspension;
                    *lateral = friction2 * suspension;
                },
            ),
        })
    }

    /// The data of a wheel.
    pub fn get_wheel(&self, wheel_index: u32) -> &WheelWV {
        &self.wheels[wheel_index as usize]
    }

    /// The data of all wheels.
    pub fn get_wheels(&self) -> &[WheelWV] {
        &self.wheels
    }

    /// The input of the driver: `forward` from -1 to 1 for an automatic gear box and from 0 to 1 for a manual one is the
    /// wished direction and the gas pedal, `right` from -1 to 1 the steering (1 is right), `brake` and `hand_brake` from
    /// 0 to 1.
    pub fn set_driver_input(&mut self, forward: f32, right: f32, brake: f32, hand_brake: f32) {
        self.forward_input = forward;
        self.right_input = right;
        self.brake_input = brake;
        self.hand_brake_input = hand_brake;
    }

    /// See [`set_driver_input`](Self::set_driver_input).
    pub fn set_forward_input(&mut self, forward: f32) {
        self.forward_input = forward;
    }

    /// See [`set_driver_input`](Self::set_driver_input).
    pub fn get_forward_input(&self) -> f32 {
        self.forward_input
    }

    /// See [`set_driver_input`](Self::set_driver_input).
    pub fn set_right_input(&mut self, right: f32) {
        self.right_input = right;
    }

    /// See [`set_driver_input`](Self::set_driver_input).
    pub fn get_right_input(&self) -> f32 {
        self.right_input
    }

    /// See [`set_driver_input`](Self::set_driver_input).
    pub fn set_brake_input(&mut self, brake: f32) {
        self.brake_input = brake;
    }

    /// See [`set_driver_input`](Self::set_driver_input).
    pub fn get_brake_input(&self) -> f32 {
        self.brake_input
    }

    /// See [`set_driver_input`](Self::set_driver_input).
    pub fn set_hand_brake_input(&mut self, hand_brake: f32) {
        self.hand_brake_input = hand_brake;
    }

    /// See [`set_driver_input`](Self::set_driver_input).
    pub fn get_hand_brake_input(&self) -> f32 {
        self.hand_brake_input
    }

    /// The engine.
    pub fn get_engine(&self) -> &VehicleEngine {
        &self.engine
    }

    /// The engine. Changes work from the next step.
    pub fn get_engine_mut(&mut self) -> &mut VehicleEngine {
        &mut self.engine
    }

    /// The gear box.
    pub fn get_transmission(&self) -> &VehicleTransmission {
        &self.transmission
    }

    /// The gear box. Changes work from the next step.
    pub fn get_transmission_mut(&mut self) -> &mut VehicleTransmission {
        &mut self.transmission
    }

    /// Sets the place of the RPM meter in the space of the body, and its size. C++: `SetRPMMeter`.
    #[cfg(feature = "debug-renderer")]
    pub fn set_rpm_meter(&mut self, position: rustyjolt_math::Vec3, size: f32) {
        self.rpm_meter = super::draw::RPMMeter::new(position, size);
    }

    /// The differentials.
    pub fn get_differentials(&self) -> &[VehicleDifferentialSettings] {
        &self.differentials
    }

    /// The differentials. Changes work from the next step. One with a wheel index that does not exist drives nothing.
    pub fn get_differentials_mut(&mut self) -> &mut Vec<VehicleDifferentialSettings> {
        &mut self.differentials
    }

    /// See [`WheeledVehicleControllerSettings::differential_limited_slip_ratio`].
    pub fn get_differential_limited_slip_ratio(&self) -> f32 {
        self.differential_limited_slip_ratio
    }

    /// See [`get_differential_limited_slip_ratio`](Self::get_differential_limited_slip_ratio).
    pub fn set_differential_limited_slip_ratio(&mut self, ratio: f32) {
        self.differential_limited_slip_ratio = ratio;
    }

    /// Replaces the function that limits the impulses of the tires: by default friction times suspension impulse. It
    /// runs while the solver holds the bodies and the constraints, so it must not call the physics system: that can panic
    /// or can wait for ever.
    pub fn set_tire_max_impulse_callback(&mut self, callback: Box<TireMaxImpulseCallback>) {
        self.tire_max_impulse_callback = callback;
    }

    /// The average speed of the driven wheels, as revolutions per minute at the clutch. NaN without driven wheels, as
    /// C++, which divides 0 by 0.
    pub fn get_wheel_speed_at_clutch(&self, vehicle: &Vehicle) -> f32 {
        let mut speed = 0.0;
        let mut num_driven_wheels = 0;
        for d in self.usable_differentials() {
            for wheel in [d.left_wheel, d.right_wheel] {
                if wheel >= 0 {
                    speed += vehicle.wheels[wheel as usize].angular_velocity * d.differential_ratio;
                    num_driven_wheels += 1;
                }
            }
        }
        speed / num_driven_wheels as f32
            * VehicleEngine::ANGULAR_VELOCITY_TO_RPM
            * self.transmission.get_current_ratio()
    }

    /// The settings that create this controller again, as a value.
    pub(crate) fn to_settings(&self) -> WheeledVehicleControllerSettings {
        WheeledVehicleControllerSettings {
            engine: self.engine.settings.clone(),
            transmission: self.transmission.settings.clone(),
            differentials: self.differentials.clone(),
            differential_limited_slip_ratio: self.differential_limited_slip_ratio,
        }
    }

    /// The differentials whose wheels exist. The indices can be changed after `new`, and C++ does not examine them.
    fn usable_differentials(&self) -> impl Iterator<Item = &VehicleDifferentialSettings> {
        let wheels = self.wheels.len() as i32;
        self.differentials
            .iter()
            .filter(move |d| [d.left_wheel, d.right_wheel].iter().all(|w| (-1..wheels).contains(w)))
    }

    /// The differentials that have wheels, with the part of the engine torque of each.
    fn driven_differentials(&self, vehicle: &Vehicle) -> Vec<DrivenDifferential> {
        let mut driven = Vec::with_capacity(self.differentials.len());
        let (mut omega_min, mut omega_max) = (f32::MAX, 0.0_f32);
        for d in self.usable_differentials() {
            let mut omega = 0.0;
            let mut count = 0;
            for wheel in [d.left_wheel, d.right_wheel] {
                if wheel != -1 {
                    omega += vehicle.wheels[wheel as usize].angular_velocity;
                    count += 1;
                }
            }
            if count > 0 {
                // The differentials can turn in different directions
                let omega = (omega * d.differential_ratio / count as f32).abs();
                driven.push(DrivenDifferential {
                    differential: *d,
                    angular_velocity: omega,
                    torque_ratio: d.engine_torque_ratio,
                    temp_torque_factor: 0.0,
                });
                omega_min = std_min(omega_min, omega);
                omega_max = std_max(omega_max, omega);
            }
        }

        // A limited slip between the differentials, when their velocities differ
        if self.differential_limited_slip_ratio < f32::MAX && omega_max > omega_min {
            // The fastest differential gets the factor 0, the slowest 1
            let mut sum_factor = 0.0;
            for d in &mut driven {
                d.temp_torque_factor = (omega_max - d.angular_velocity) / (omega_max - omega_min);
                sum_factor += d.temp_torque_factor;
            }
            for d in &mut driven {
                d.temp_torque_factor /= sum_factor;
            }

            // No division by zero
            let omega_min = std_max(1.0e-3, omega_min);
            let omega_max = std_max(1.0e-3, omega_max);

            // 0 when the wheels turn at the same rate, 1 at the limited slip ratio
            let alpha = std_min((omega_max / omega_min - 1.0) / (self.differential_limited_slip_ratio - 1.0), 1.0);
            debug_assert!(alpha >= 0.0);
            let one_min_alpha = 1.0 - alpha;

            for d in &mut driven {
                d.torque_ratio = one_min_alpha * d.torque_ratio + alpha * d.temp_torque_factor;
            }
        }

        debug_assert!(
            driven.is_empty()
                || self.usable_differentials().count() < self.differentials.len()
                || (driven.iter().fold(0.0, |sum, d| sum + d.torque_ratio) - 1.0_f32).abs() < 1.0e-6
        );
        driven
    }

    /// The wheels of the driven differentials, with their ratios to the clutch.
    fn driven_wheels(&self, vehicle: &Vehicle) -> Vec<DrivenWheel> {
        let mut driven = Vec::with_capacity(self.wheels.len());
        let transmission_ratio = self.transmission.get_current_ratio();
        for dd in self.driven_differentials(vehicle) {
            let d = dd.differential;
            let clutch_to_wheel_ratio = transmission_ratio * d.differential_ratio;
            let mut add = |wheel: i32, torque_ratio: f32| {
                driven.push(DrivenWheel {
                    wheel: wheel as usize,
                    clutch_to_wheel_ratio,
                    clutch_to_wheel_torque_ratio: torque_ratio,
                    estimated_angular_impulse: 0.0,
                });
            };
            if d.left_wheel != -1 && d.right_wheel != -1 {
                let (left, right) = d.calculate_torque_ratio(
                    vehicle.wheels[d.left_wheel as usize].angular_velocity,
                    vehicle.wheels[d.right_wheel as usize].angular_velocity,
                );
                add(d.left_wheel, dd.torque_ratio * left);
                add(d.right_wheel, dd.torque_ratio * right);
            } else if d.left_wheel != -1 {
                add(d.left_wheel, dd.torque_ratio);
            } else if d.right_wheel != -1 {
                add(d.right_wheel, dd.torque_ratio);
            }
        }
        driven
    }

    /// Finds the new angular velocities of the engine and the driven wheels with implicit Euler. Returns false when the
    /// engine is not connected.
    ///
    /// The torque at the clutch is `S (we - sum(R(j) ww(j)) / N)`: S the strength of the clutch, we and ww(j) the angular
    /// velocities of the engine and of wheel j, R(j) the ratio from clutch to wheel. With the engine torque TE, the other
    /// torques TW(i) on a wheel and the part F(i) of the clutch torque that wheel i gets:
    ///
    /// `ww(i)' + S dt F(i) R(i) (sum(R(j) ww(j)') / N - we') / Iw(i) = ww(i) + dt TW(i) / Iw(i)`
    ///
    /// `we' + S dt (we' - sum(R(j) ww(j)') / N) / Ie = we + dt TE / Ie`
    ///
    /// The rows of the wheels are in the order of `driven`, the engine is last.
    fn solve_engine_and_wheels(
        &mut self,
        driven: &mut [DrivenWheel],
        vehicle: &mut Vehicle,
        engine_torque: f32,
        delta_time: f32,
    ) -> bool {
        if driven.is_empty() {
            return false;
        }
        let n = driven.len() + 1;
        let engine = n - 1;
        let mut a = DynMatrix::new(n, n);
        let mut b = DynMatrix::new(n, 1);
        let num_driven_wheels = driven.len() as f32;
        let engine_velocity = self.engine.get_angular_velocity();
        let clutch_strength = if self.transmission.get_current_ratio() != 0.0 {
            self.transmission.get_clutch_friction() * self.transmission.clutch_strength
        } else {
            0.0
        };
        let dt_div_ie = delta_time / self.engine.inertia;
        // The impulses of the last step are from another delta time
        let impulse_scale = if self.previous_delta_time > 0.0 { delta_time / self.previous_delta_time } else { 0.0 };

        for i in 0..driven.len() {
            let settings = &self.wheels[driven[i].wheel].settings;
            let wheel = &vehicle.wheels[driven[i].wheel];
            let inertia = settings.inertia;
            let s_r = clutch_strength * driven[i].clutch_to_wheel_ratio;
            let dt_s_r_f_div_iw = delta_time * s_r * driven[i].clutch_to_wheel_torque_ratio / inertia;

            for (j, other) in driven.iter().enumerate() {
                a[(i, j)] = dt_s_r_f_div_iw * other.clutch_to_wheel_ratio / num_driven_wheels;
            }
            a[(i, i)] += 1.0;
            a[(i, engine)] = -dt_s_r_f_div_iw;

            // The angular impulse from outside on the wheel: TW(i) * dt
            let mut dt_tw = 0.0;
            let brake_torque =
                self.brake_input * settings.max_brake_torque + self.hand_brake_input * settings.max_hand_brake_torque;
            if brake_torque > 0.0 {
                // A locked wheel takes the sign of the transmission
                let direction = if wheel.angular_velocity != 0.0 {
                    sign(wheel.angular_velocity)
                } else {
                    sign(self.transmission.get_current_ratio())
                };
                dt_tw = direction * delta_time * brake_torque;
            }
            if wheel.has_contact() {
                // The torque of the ground contact is not known yet: estimate it with the impulse of the last step
                dt_tw += impulse_scale * wheel.get_longitudinal_lambda() * settings.base.radius;
            }
            driven[i].estimated_angular_impulse = dt_tw;

            b[(i, 0)] = wheel.angular_velocity - dt_tw / inertia;
            a[(engine, i)] = -dt_div_ie * s_r / num_driven_wheels;
        }

        a[(engine, engine)] = 1.0 + dt_div_ie * clutch_strength;
        b[(engine, 0)] = engine_velocity + dt_div_ie * engine_torque;

        // A very strong clutch gets here. C++ asserts, and without assertions lets the engine run free
        if !gaussian_elimination(&mut a, &mut b, 1.0e-16) {
            return false;
        }

        for (i, w) in driven.iter().enumerate() {
            // The estimated torque is applied when the brakes and the floor are solved, so undo it
            let mut angular_velocity = b[(i, 0)];
            angular_velocity += w.estimated_angular_impulse / self.wheels[w.wheel].settings.inertia;
            vehicle.wheels[w.wheel].angular_velocity = angular_velocity;
        }
        self.engine.set_current_rpm(b[(engine, 0)] * VehicleEngine::ANGULAR_VELOCITY_TO_RPM);
        true
    }
}

impl VehicleController for WheeledVehicleController {
    fn get_settings(&self, _vehicle: &Vehicle) -> Arc<dyn VehicleControllerSettings> {
        Arc::new(self.to_settings())
    }

    fn allow_sleep(&self) -> bool {
        self.forward_input == 0.0 && self.transmission.allow_sleep() && self.engine.allow_sleep()
    }

    fn pre_collide(&mut self, vehicle: &mut Vehicle, _context: &StepListenerContext, _delta_time: f32) {
        profile!("WheeledVehicleController::PreCollide");
        for (wheel, wv) in vehicle.wheels.iter_mut().zip(&self.wheels) {
            wheel.steer_angle = -self.right_input * wv.settings.max_steer_angle;
        }
    }

    fn post_collide(&mut self, vehicle: &mut Vehicle, context: &StepListenerContext, delta_time: f32) {
        profile!("WheeledVehicleController::PostCollide");
        // To see if the engine speeds up
        let old_engine_rpm = self.engine.get_current_rpm();

        // Turn the wheels before the torque, as friction slows them down again
        for (i, wheel) in self.wheels.iter_mut().enumerate() {
            wheel.update(i, delta_time, vehicle, context);
        }

        // An automatic gear box does not accelerate the engine while it switches
        let mut forward_input = self.forward_input.abs();
        if self.transmission.mode == ETransmissionMode::Auto {
            forward_input *= self.transmission.get_clutch_friction();
        }

        self.engine.apply_damping(delta_time);
        let engine_torque = self.engine.get_torque(forward_input);

        let mut driven = self.driven_wheels(vehicle);
        if !self.solve_engine_and_wheels(&mut driven, vehicle, engine_torque, delta_time) {
            // All torque turns the engine
            self.engine.apply_torque(engine_torque, delta_time);
        }

        // Do not shift up while a wheel slips or the engine slows down, as after a jump
        let wheels_slipping = driven.iter().any(|w| {
            w.clutch_to_wheel_torque_ratio > 0.0
                && (!vehicle.wheels[w.wheel].has_contact() || self.wheels[w.wheel].longitudinal_slip > 0.1)
        });
        let can_shift_up = !wheels_slipping && self.engine.get_current_rpm() >= old_engine_rpm;

        self.transmission.update(delta_time, self.engine.get_current_rpm(), self.forward_input, can_shift_up);

        for (wheel, wv) in vehicle.wheels.iter_mut().zip(&mut self.wheels) {
            let settings = &wv.settings;
            let brake_torque =
                self.brake_input * settings.max_brake_torque + self.hand_brake_input * settings.max_hand_brake_torque;
            wv.brake_impulse = 0.0;
            if brake_torque > 0.0 {
                let torque_to_lock = wheel.angular_velocity.abs() * settings.inertia / delta_time;
                if brake_torque > torque_to_lock {
                    wheel.angular_velocity = 0.0;
                    wv.brake_impulse = (brake_torque - torque_to_lock) * delta_time / settings.base.radius;
                } else {
                    wheel.angular_velocity +=
                        -sign(wheel.angular_velocity) * brake_torque * delta_time / settings.inertia;
                }
            }
        }

        // To scale the impulses of this step in the next one
        self.previous_delta_time = delta_time;
    }

    fn solve_longitudinal_and_lateral_constraints(
        &mut self,
        vehicle: &mut Vehicle,
        bodies: Bodies,
        delta_time: f32,
    ) -> bool {
        let mut impulse = false;
        let mut chassis = vehicle.pitch_roll_bodies.load_body(bodies.arrays(), 0);
        let Some(body) = bodies.try_get(vehicle.body) else { return impulse };
        for (i, (wheel, wv)) in (0..).zip(vehicle.wheels.iter_mut().zip(&mut self.wheels)) {
            if !wheel.has_contact() {
                continue;
            }
            let settings = &wv.settings;

            let mut max_longitudinal = 0.0;
            wv.max_lateral_impulse = 0.0;
            (self.tire_max_impulse_callback)(
                i,
                &mut max_longitudinal,
                &mut wv.max_lateral_impulse,
                wheel.get_suspension_lambda(),
                wv.combined_longitudinal_friction,
                wv.combined_lateral_friction,
                wv.longitudinal_slip,
                wv.lateral_slip,
                delta_time,
            );

            // The velocity between wheel and floor along the wheel. The impulses of the other wheels changed it
            let relative_velocity = point_velocity(body, chassis, wheel) - wheel.get_contact_point_velocity();
            let longitudinal_velocity = relative_velocity.dot(wheel.get_contact_longitudinal());

            if wv.brake_impulse != 0.0 {
                let brake_impulse = std_min(wv.brake_impulse, max_longitudinal);

                // The brakes must not accelerate the vehicle
                let (min, max) =
                    if longitudinal_velocity >= 0.0 { (-brake_impulse, 0.0) } else { (0.0, brake_impulse) };

                // Locked brakes are strong enough to hold the wheel, so it does not turn
                impulse |= wheel.solve_longitudinal_with_chassis(bodies, &mut chassis, min, max);
            } else {
                // The impulse that makes the velocity between wheel and ground zero in one step
                let desired_angular_velocity = longitudinal_velocity / settings.base.radius;
                let linear_impulse =
                    (wheel.angular_velocity - desired_angular_velocity) * settings.inertia / settings.base.radius;

                let previous_lambda = wheel.get_longitudinal_lambda();
                let lambda = clamp(previous_lambda + linear_impulse, -max_longitudinal, max_longitudinal);
                impulse |= wheel.solve_longitudinal_with_chassis(bodies, &mut chassis, lambda, lambda);

                wheel.angular_velocity -=
                    (wheel.get_longitudinal_lambda() - previous_lambda) * settings.base.radius / settings.inertia;
            }
        }

        for (wheel, wv) in vehicle.wheels.iter_mut().zip(&self.wheels) {
            if wheel.has_contact() {
                let max = wv.max_lateral_impulse;
                impulse |= wheel.solve_lateral_with_chassis(bodies, &mut chassis, -max, max);
            }
        }
        impulse
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.forward_input.save_binary_state(stream)?;
        self.right_input.save_binary_state(stream)?;
        self.brake_input.save_binary_state(stream)?;
        self.hand_brake_input.save_binary_state(stream)?;
        self.previous_delta_time.save_binary_state(stream)?;
        self.engine.save_state(stream)?;
        self.transmission.save_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        let mut reader = StreamIn::without_factory(stream);
        self.forward_input.restore_binary_state(&mut reader)?;
        self.right_input.restore_binary_state(&mut reader)?;
        self.brake_input.restore_binary_state(&mut reader)?;
        self.hand_brake_input.restore_binary_state(&mut reader)?;
        self.previous_delta_time.restore_binary_state(&mut reader)?;
        self.engine.restore_state(stream)?;
        self.transmission.restore_state(stream)
    }

    #[cfg(feature = "debug-renderer")]
    fn draw(&self, renderer: &dyn rustyjolt_debug::DebugRenderer, vehicle: &Vehicle, body: BodyRef, size: f32) {
        self.draw_wheeled(renderer, vehicle, body, size);
    }
}
