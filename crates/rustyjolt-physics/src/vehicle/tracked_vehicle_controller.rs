// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `TrackedVehicleController.h`.

use crate::*;
use rustyjolt_math::{JPH_PI, clamp, sign, std_max, std_min};
use rustyjolt_stream::{BinaryState, SerializableObject, StreamIn, dynamic_cast, rtti};
use std::io::{Result, Write};
use std::sync::Arc;

/// The settings of a wheel of a vehicle with tracks.
#[derive(Clone, Debug)]
pub struct WheelSettingsTV {
    /// The base class of C++.
    pub base: WheelSettingsBase,
    /// The friction of the track in the forward direction.
    pub longitudinal_friction: f32,
    /// The friction of the track sideways.
    pub lateral_friction: f32,
}

impl Default for WheelSettingsTV {
    fn default() -> Self {
        Self { base: Default::default(), longitudinal_friction: 4.0, lateral_friction: 2.0 }
    }
}

rtti!(WheelSettingsTV, "WheelSettingsTV": dyn WheelSettings {
    ..base,
    "mLongitudinalFriction": longitudinal_friction,
    "mLateralFriction": lateral_friction,
});

impl WheelSettings for WheelSettingsTV {
    fn base(&self) -> &WheelSettingsBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut WheelSettingsBase {
        &mut self.base
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        BinaryState::save_binary_state(&self.base, stream)?;
        self.longitudinal_friction.save_binary_state(stream)?;
        self.lateral_friction.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        BinaryState::restore_binary_state(&mut self.base, stream)?;
        self.longitudinal_friction.restore_binary_state(stream)?;
        self.lateral_friction.restore_binary_state(stream)
    }
}

/// What a [`TrackedVehicleController`] has for each wheel in addition to [`Wheel`]. C++ derives the wheel from `Wheel`.
#[derive(Clone, Copy, Debug)]
pub struct WheelTV {
    /// The track of the wheel, -1 before the first step.
    pub track_index: i32,
    /// The friction of track and ground together, in the forward direction.
    pub combined_longitudinal_friction: f32,
    /// The same sideways.
    pub combined_lateral_friction: f32,
    /// The impulse of the brakes on the ground.
    pub brake_impulse: f32,
    /// The friction of the settings.
    friction: [f32; 2],
}

/// The description of a [`TrackedVehicleController`]. The values are for a tank with a tenth of its real mass.
#[derive(Clone, Debug)]
pub struct TrackedVehicleControllerSettings {
    /// The engine.
    pub engine: VehicleEngineSettings,
    /// The gear box.
    pub transmission: VehicleTransmissionSettings,
    /// The left and the right track, see [`ETrackSide`].
    pub tracks: [VehicleTrackSettings; 2],
}

impl Default for TrackedVehicleControllerSettings {
    fn default() -> Self {
        Self {
            engine: VehicleEngineSettings { min_rpm: 500.0, max_rpm: 4000.0, max_torque: 500.0, ..Default::default() },
            transmission: VehicleTransmissionSettings {
                shift_down_rpm: 1000.0,
                shift_up_rpm: 3500.0,
                gear_ratios: vec![4.0, 3.0, 2.0, 1.0],
                reverse_gear_ratios: vec![-4.0, -3.0],
                ..Default::default()
            },
            tracks: Default::default(),
        }
    }
}

rtti!(TrackedVehicleControllerSettings, "TrackedVehicleControllerSettings": dyn VehicleControllerSettings {
    "mEngine": engine,
    "mTransmission": transmission,
    "mTracks": tracks,
});

impl VehicleControllerSettings for TrackedVehicleControllerSettings {
    /// Gives an error also for a wheel that is in no track, for which C++ reads outside of its tracks.
    fn construct_controller(
        &self,
        wheels: &[Arc<dyn WheelSettings>],
    ) -> std::result::Result<Box<dyn VehicleController>, VehicleError> {
        let wheels = (0..)
            .zip(wheels)
            .map(|(i, settings)| {
                let s = dynamic_cast::<WheelSettingsTV>(settings.clone().as_object()).ok_or(VehicleError::Wheel(i))?;
                Ok(WheelTV {
                    track_index: -1,
                    combined_longitudinal_friction: 0.0,
                    combined_lateral_friction: 0.0,
                    brake_impulse: 0.0,
                    friction: [s.longitudinal_friction, s.lateral_friction],
                })
            })
            .collect::<std::result::Result<Vec<_>, _>>()?;
        for (i, track) in (0..).zip(&self.tracks) {
            // C++ reads the driven wheel only for the wheels of the track
            let driven = track.wheels.first().map(|_| &track.driven_wheel);
            if track.wheels.iter().chain(driven).any(|&wheel| wheel as usize >= wheels.len()) {
                return Err(VehicleError::Track(i));
            }
        }
        if let Some(i) = (0..wheels.len() as u32).find(|i| !self.tracks.iter().any(|t| t.wheels.contains(i))) {
            return Err(VehicleError::Wheel(i));
        }

        debug_assert!(self.engine.min_rpm >= 0.0 && self.engine.min_rpm <= self.engine.max_rpm);
        let t = &self.transmission;
        debug_assert!(t.gear_ratios.iter().all(|&r| r > 0.0) && t.reverse_gear_ratios.iter().all(|&r| r < 0.0));
        debug_assert!(t.switch_time >= 0.0 && t.shift_down_rpm > 0.0 && t.shift_up_rpm > t.shift_down_rpm);
        debug_assert!(t.mode != ETransmissionMode::Auto || t.shift_up_rpm < self.engine.max_rpm);
        for track in &self.tracks {
            debug_assert!(track.inertia >= 0.0 && track.angular_damping >= 0.0);
            debug_assert!(track.max_brake_torque >= 0.0 && track.differential_ratio > 0.0);
        }

        let mut engine = VehicleEngine::new(self.engine.clone());
        engine.set_current_rpm(engine.min_rpm);
        Ok(Box::new(TrackedVehicleController {
            forward_input: 0.0,
            left_ratio: 1.0,
            right_ratio: 1.0,
            brake_input: 0.0,
            engine,
            transmission: VehicleTransmission::new(t.clone()),
            tracks: self.tracks.clone().map(|settings| VehicleTrack { settings, angular_velocity: 0.0 }),
            wheels,
            #[cfg(feature = "debug-renderer")]
            rpm_meter: Default::default(),
        }))
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.get_rtti().get_hash().save_binary_state(stream)?;
        self.engine.save_binary_state(stream)?;
        self.transmission.save_binary_state(stream)?;
        self.tracks.iter().try_for_each(|track| track.save_binary_state(stream))
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.engine.restore_binary_state(stream)?;
        self.transmission.restore_binary_state(stream)?;
        self.tracks.iter_mut().try_for_each(|track| track.restore_binary_state(stream))
    }
}

/// Drives a vehicle with two tracks.
pub struct TrackedVehicleController {
    forward_input: f32,
    left_ratio: f32,
    right_ratio: f32,
    brake_input: f32,
    engine: VehicleEngine,
    transmission: VehicleTransmission,
    tracks: VehicleTracks,
    wheels: Vec<WheelTV>,
    #[cfg(feature = "debug-renderer")]
    pub(super) rpm_meter: super::draw::RPMMeter,
}

impl TrackedVehicleController {
    /// The input of the driver.
    ///
    /// - `forward`: from -1 to 1 in auto mode and from 0 to 1 in manual mode, the direction and the gas pedal.
    /// - `left_ratio`, `right_ratio`: from -1 to 1 and not 0, a factor on the speed of the track, to steer.
    /// - `brake`: from 0 to 1.
    pub fn set_driver_input(&mut self, forward: f32, left_ratio: f32, right_ratio: f32, brake: f32) {
        debug_assert!(left_ratio != 0.0 && right_ratio != 0.0);
        self.forward_input = forward;
        self.left_ratio = left_ratio;
        self.right_ratio = right_ratio;
        self.brake_input = brake;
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
    pub fn set_left_ratio(&mut self, left_ratio: f32) {
        debug_assert!(left_ratio != 0.0);
        self.left_ratio = left_ratio;
    }

    /// See [`set_driver_input`](Self::set_driver_input).
    pub fn get_left_ratio(&self) -> f32 {
        self.left_ratio
    }

    /// See [`set_driver_input`](Self::set_driver_input).
    pub fn set_right_ratio(&mut self, right_ratio: f32) {
        debug_assert!(right_ratio != 0.0);
        self.right_ratio = right_ratio;
    }

    /// See [`set_driver_input`](Self::set_driver_input).
    pub fn get_right_ratio(&self) -> f32 {
        self.right_ratio
    }

    /// See [`set_driver_input`](Self::set_driver_input).
    pub fn set_brake_input(&mut self, brake: f32) {
        self.brake_input = brake;
    }

    /// See [`set_driver_input`](Self::set_driver_input).
    pub fn get_brake_input(&self) -> f32 {
        self.brake_input
    }

    /// The engine.
    pub fn get_engine(&self) -> &VehicleEngine {
        &self.engine
    }

    /// The engine. Changes take effect in the next step.
    pub fn get_engine_mut(&mut self) -> &mut VehicleEngine {
        &mut self.engine
    }

    /// The gear box.
    pub fn get_transmission(&self) -> &VehicleTransmission {
        &self.transmission
    }

    /// The gear box. Changes take effect in the next step.
    pub fn get_transmission_mut(&mut self) -> &mut VehicleTransmission {
        &mut self.transmission
    }

    /// Sets the place of the RPM meter in the space of the body, and its size. C++: `SetRPMMeter`.
    #[cfg(feature = "debug-renderer")]
    pub fn set_rpm_meter(&mut self, position: rustyjolt_math::Vec3, size: f32) {
        self.rpm_meter = super::draw::RPMMeter::new(position, size);
    }

    /// The tracks.
    pub fn get_tracks(&self) -> &VehicleTracks {
        &self.tracks
    }

    /// The tracks. Changes take effect in the next step. An index of a wheel that does not exist is ignored.
    pub fn get_tracks_mut(&mut self) -> &mut VehicleTracks {
        &mut self.tracks
    }

    /// The data of the wheels, with the indices of [`Vehicle::get_wheels`].
    pub fn get_wheels(&self) -> &[WheelTV] {
        &self.wheels
    }

    /// `WheelTV::CalculateAngularVelocity`: from the velocity of the track.
    fn calculate_angular_velocity(&self, wheels: &mut [Wheel], index: usize) {
        let Some(track) = self.tracks.get(self.wheels[index].track_index as usize) else { return };
        let Some(driven) = wheels.get(track.driven_wheel as usize) else { return };
        let velocity = track.angular_velocity * driven.radius / wheels[index].radius;
        wheels[index].angular_velocity = velocity;
    }

    /// Applies the ratio between the tracks according to their inertias.
    fn sync_left_right_tracks(&mut self) {
        let (left, right) = (self.left_ratio, self.right_ratio);
        let [tl, tr] = &mut self.tracks;
        let numerator = left * tr.angular_velocity - right * tl.angular_velocity;
        if left * right > 0.0 {
            let impulse = numerator / (left * tr.settings.inertia + right * tl.settings.inertia);
            tl.angular_velocity += impulse * tl.settings.inertia;
            tr.angular_velocity -= impulse * tr.settings.inertia;
        } else {
            let impulse = numerator / (right * tl.settings.inertia - left * tr.settings.inertia);
            tl.angular_velocity += impulse * tl.settings.inertia;
            tr.angular_velocity += impulse * tr.settings.inertia;
        }
    }
}

impl VehicleController for TrackedVehicleController {
    fn get_settings(&self, _vehicle: &Vehicle) -> Arc<dyn VehicleControllerSettings> {
        Arc::new(TrackedVehicleControllerSettings {
            engine: self.engine.settings.clone(),
            transmission: self.transmission.settings.clone(),
            tracks: self.tracks.each_ref().map(|track| track.settings.clone()),
        })
    }

    fn allow_sleep(&self) -> bool {
        self.forward_input == 0.0 && self.transmission.allow_sleep() && self.engine.allow_sleep()
    }

    fn pre_collide(&mut self, _vehicle: &mut Vehicle, _context: &StepListenerContext, delta_time: f32) {
        for (i, track) in (0..).zip(&self.tracks) {
            for &wheel in &track.settings.wheels {
                if let Some(wheel) = self.wheels.get_mut(wheel as usize) {
                    wheel.track_index = i;
                }
            }
        }

        // dw/dt = -c * w
        for track in &mut self.tracks {
            track.angular_velocity *= std_max(0.0, 1.0 - track.settings.angular_damping * delta_time);
        }
    }

    fn post_collide(&mut self, vehicle: &mut Vehicle, context: &StepListenerContext, delta_time: f32) {
        profile!("TrackedVehicleController::PostCollide");
        // Turn the wheels before the torque, because friction slows them down again
        for i in 0..vehicle.wheels.len() {
            self.calculate_angular_velocity(&mut vehicle.wheels, i);
            let wheel = &mut vehicle.wheels[i];
            wheel.angle = (wheel.angle + wheel.angular_velocity * delta_time) % (2.0 * JPH_PI);

            let [mut longitudinal, mut lateral] = [0.0; 2];
            let body = context.step.body(wheel.contact_body).filter(|_| wheel.is_contact_body_valid);
            if let Some(body) = body {
                [longitudinal, lateral] = self.wheels[i].friction;
                let sub_shape = wheel.contact_sub_shape;
                vehicle.combine_friction(i as u32, &mut longitudinal, &mut lateral, body, sub_shape);
            }
            let data = &mut self.wheels[i];
            data.brake_impulse = 0.0;
            data.combined_longitudinal_friction = longitudinal;
            data.combined_lateral_friction = lateral;
        }

        // The speed of the engine from the tracks
        let mut can_engine_apply_torque = false;
        if self.transmission.get_current_gear() != 0 && self.transmission.get_clutch_friction() > 1.0e-3 {
            let forward = self.transmission.get_current_ratio() >= 0.0;
            let mut fastest = if forward { -f32::MAX } else { f32::MAX };
            for track in &self.tracks {
                let speed = track.angular_velocity * track.settings.differential_ratio;
                fastest = if forward { std_max(fastest, speed) } else { std_min(fastest, speed) };
                let has_contact = |&w: &u32| vehicle.wheels.get(w as usize).is_some_and(Wheel::has_contact);
                can_engine_apply_torque |= track.settings.wheels.iter().any(has_contact);
            }

            // Only if the tracks are connected to the engine
            if fastest > -f32::MAX && fastest < f32::MAX {
                let ratio = self.transmission.get_current_ratio();
                self.engine.set_current_rpm(fastest * ratio * VehicleEngine::ANGULAR_VELOCITY_TO_RPM);
            }
        } else {
            self.engine.apply_damping(delta_time);

            // The automatic transmission does not accelerate the engine while it shifts
            let manual = self.transmission.mode == ETransmissionMode::Manual;
            let forward_input = if manual { self.forward_input.abs() } else { 0.0 };
            self.engine.apply_torque(self.engine.get_torque(forward_input), delta_time);
        }

        // Gears go up only while the tracks roll in the same direction
        let can_shift_up = self.left_ratio * self.right_ratio > 0.0 && can_engine_apply_torque;
        self.transmission.update(delta_time, self.engine.get_current_rpm(), self.forward_input, can_shift_up);

        let transmission_ratio = self.transmission.get_current_ratio();
        let transmission_torque = self.transmission.get_clutch_friction()
            * transmission_ratio
            * self.engine.get_torque(self.forward_input.abs());
        if transmission_torque != 0.0 {
            for (track, ratio) in self.tracks.iter_mut().zip([self.left_ratio, self.right_ratio]) {
                let differential_ratio = track.settings.differential_ratio;
                // The velocity of the driven wheel at this RPM, with 0.1% for numerical errors
                let max_velocity = self.engine.get_current_rpm()
                    / (transmission_ratio * differential_ratio * ratio * VehicleEngine::ANGULAR_VELOCITY_TO_RPM)
                    * 1.001;
                let torque = differential_ratio * ratio * transmission_torque;
                if track.angular_velocity * max_velocity < 0.0 || track.angular_velocity.abs() < max_velocity.abs() {
                    track.angular_velocity += torque * delta_time / track.settings.inertia;
                }
            }
        }

        self.sync_left_right_tracks();

        for track in &mut self.tracks {
            let mut brake_torque = self.brake_input * track.settings.max_brake_torque;
            if brake_torque > 0.0 {
                let torque_to_lock = track.angular_velocity.abs() * track.settings.inertia / delta_time;
                if brake_torque > torque_to_lock {
                    track.angular_velocity = 0.0;
                    brake_torque -= torque_to_lock;
                } else {
                    track.angular_velocity -=
                        sign(track.angular_velocity) * brake_torque * delta_time / track.settings.inertia;
                }
            }

            if brake_torque > 0.0 {
                // The rest goes to the ground through the wheels that touch it
                let mut total_radius = 0.0;
                for &w in &track.settings.wheels {
                    if let Some(wheel) = vehicle.wheels.get(w as usize).filter(|wheel| wheel.has_contact()) {
                        total_radius += wheel.settings.base().radius;
                    }
                }
                if total_radius > 0.0 {
                    brake_torque /= total_radius;
                    for &w in &track.settings.wheels {
                        if vehicle.wheels.get(w as usize).is_some_and(Wheel::has_contact) {
                            self.wheels[w as usize].brake_impulse = brake_torque * delta_time;
                        }
                    }
                }
            }
        }

        for i in 0..vehicle.wheels.len() {
            self.calculate_angular_velocity(&mut vehicle.wheels, i);
        }
    }

    fn solve_longitudinal_and_lateral_constraints(
        &mut self,
        vehicle: &mut Vehicle,
        bodies: Bodies,
        _delta_time: f32,
    ) -> bool {
        let mut impulse = false;
        let mut chassis = vehicle.pitch_roll_bodies.load_body(bodies.arrays(), 0);
        let body = bodies.get_or_fixed_to_world(vehicle.body);

        for i in 0..vehicle.wheels.len() {
            if !vehicle.wheels[i].has_contact() {
                continue;
            }
            let data = self.wheels[i];
            let track_index = data.track_index as usize;
            let Some(track) = self.tracks.get(track_index) else { continue };
            let wheel = &mut vehicle.wheels[i];
            let radius = wheel.radius;
            let max_friction_impulse = data.combined_longitudinal_friction * wheel.get_suspension_lambda();

            // The velocity of the contact point relative to the ground, along the wheel
            let relative_velocity = point_velocity(*body, chassis, wheel) - wheel.get_contact_point_velocity();
            let relative_velocity = relative_velocity.dot(wheel.get_contact_longitudinal());

            if data.brake_impulse != 0.0 {
                // Never an impulse that accelerates the vehicle
                let brake_impulse = std_min(data.brake_impulse, max_friction_impulse);
                let (min, max) = if relative_velocity >= 0.0 { (-brake_impulse, 0.0) } else { (0.0, brake_impulse) };
                impulse |= wheel.solve_longitudinal_with_chassis(bodies, &mut chassis, min, max);
            } else {
                // The impulse that makes track and ground equally fast, limited by the friction
                let desired_angular_velocity = relative_velocity / radius;
                let linear_impulse =
                    (track.angular_velocity - desired_angular_velocity) * track.settings.inertia / radius;
                let previous_lambda = wheel.get_longitudinal_lambda();
                let lambda = clamp(previous_lambda + linear_impulse, -max_friction_impulse, max_friction_impulse);
                impulse |= wheel.solve_longitudinal_with_chassis(bodies, &mut chassis, lambda, lambda);

                let applied = wheel.get_longitudinal_lambda() - previous_lambda;
                let track = &mut self.tracks[track_index];
                track.angular_velocity -= applied * radius / track.settings.inertia;
                self.sync_left_right_tracks();
            }
        }

        for i in 0..vehicle.wheels.len() {
            if vehicle.wheels[i].has_contact() {
                self.calculate_angular_velocity(&mut vehicle.wheels, i);
                let wheel = &mut vehicle.wheels[i];
                let max = self.wheels[i].combined_lateral_friction * wheel.get_suspension_lambda();
                impulse |= wheel.solve_lateral_with_chassis(bodies, &mut chassis, -max, max);
            }
        }

        impulse
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        [self.forward_input, self.left_ratio, self.right_ratio, self.brake_input].save_binary_state(stream)?;
        self.engine.save_state(stream)?;
        self.transmission.save_state(stream)?;
        self.tracks.iter().try_for_each(|track| track.save_state(stream))
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        let reader = &mut StreamIn::without_factory(stream);
        self.forward_input.restore_binary_state(reader)?;
        self.left_ratio.restore_binary_state(reader)?;
        self.right_ratio.restore_binary_state(reader)?;
        self.brake_input.restore_binary_state(reader)?;
        self.engine.restore_state(stream)?;
        self.transmission.restore_state(stream)?;
        self.tracks.iter_mut().try_for_each(|track| track.restore_state(stream))
    }

    #[cfg(feature = "debug-renderer")]
    fn draw(&self, renderer: &dyn rustyjolt_debug::DebugRenderer, vehicle: &Vehicle, body: BodyRef, size: f32) {
        self.draw_tracked(renderer, vehicle, body, size);
    }
}
