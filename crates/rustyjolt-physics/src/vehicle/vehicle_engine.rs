// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleEngine.h`.

use crate::StateRecorder;
use rustyjolt_math::{JPH_PI, clamp, std_max};
use rustyjolt_stream::{BinaryState, LinearCurve, StreamIn, binary_state, rtti};
use std::io::Result;
use std::ops::{Deref, DerefMut};

/// The properties of an engine.
#[derive(Clone, Debug)]
pub struct VehicleEngineSettings {
    /// The largest torque that the engine delivers (Nm).
    pub max_torque: f32,
    /// The smallest revolutions per minute without stalling.
    pub min_rpm: f32,
    /// The largest revolutions per minute.
    pub max_rpm: f32,
    /// The fraction of `max_torque` (y) over the fraction of the RPM of the engine (x). C++ calculates x as RPM / max.
    pub normalized_torque: LinearCurve,
    /// The moment of inertia (kg m^2).
    pub inertia: f32,
    /// dw/dt = -c * w. Zero or positive, usually close to 0.
    pub angular_damping: f32,
}

impl Default for VehicleEngineSettings {
    fn default() -> Self {
        let mut normalized_torque = LinearCurve::default();
        for (x, y) in [(0.0, 0.8), (0.66, 1.0), (1.0, 0.8)] {
            normalized_torque.add_point(x, y);
        }
        Self {
            max_torque: 500.0,
            min_rpm: 1000.0,
            max_rpm: 6000.0,
            normalized_torque,
            inertia: 0.5,
            angular_damping: 0.2,
        }
    }
}

binary_state!(VehicleEngineSettings { max_torque, min_rpm, max_rpm, normalized_torque, inertia, angular_damping });
rtti!(VehicleEngineSettings, "VehicleEngineSettings" {
    "mMaxTorque": max_torque, "mMinRPM": min_rpm, "mMaxRPM": max_rpm, "mNormalizedTorque": normalized_torque,
    "mInertia": inertia, "mAngularDamping": angular_damping,
});

/// An engine and how fast it turns.
#[derive(Clone, Debug)]
pub struct VehicleEngine {
    /// The properties. C++ derives the engine from them.
    pub settings: VehicleEngineSettings,
    current_rpm: f32,
}

impl Deref for VehicleEngine {
    type Target = VehicleEngineSettings;

    fn deref(&self) -> &VehicleEngineSettings {
        &self.settings
    }
}

impl DerefMut for VehicleEngine {
    fn deref_mut(&mut self) -> &mut VehicleEngineSettings {
        &mut self.settings
    }
}

impl Default for VehicleEngine {
    fn default() -> Self {
        Self::new(VehicleEngineSettings::default())
    }
}

impl VehicleEngine {
    /// Multiply an angular velocity (rad/s) with this to get the RPM. C++ calls it `cAngularVelocityToRPM`.
    pub const ANGULAR_VELOCITY_TO_RPM: f32 = 60.0 / (2.0 * JPH_PI);

    /// An engine that turns at `min_rpm`.
    pub fn new(settings: VehicleEngineSettings) -> Self {
        let current_rpm = settings.min_rpm;
        Self { settings, current_rpm }
    }

    /// Clamps the RPM between the smallest and the largest.
    pub fn clamp_rpm(&mut self) {
        self.current_rpm = clamp(self.current_rpm, self.settings.min_rpm, self.settings.max_rpm);
    }

    /// The revolutions per minute.
    pub fn get_current_rpm(&self) -> f32 {
        self.current_rpm
    }

    /// Sets the revolutions per minute and clamps them.
    pub fn set_current_rpm(&mut self, rpm: f32) {
        self.current_rpm = rpm;
        self.clamp_rpm();
    }

    /// The angular velocity in rad/s.
    pub fn get_angular_velocity(&self) -> f32 {
        self.current_rpm / Self::ANGULAR_VELOCITY_TO_RPM
    }

    /// The torque (Nm) with the gas pedal at `acceleration` in [0, 1].
    pub fn get_torque(&self, acceleration: f32) -> f32 {
        acceleration * self.max_torque * self.normalized_torque.get_value(self.current_rpm / self.max_rpm)
    }

    /// Changes the RPM by `torque` (Nm) during `delta_time` seconds.
    pub fn apply_torque(&mut self, torque: f32, delta_time: f32) {
        self.current_rpm += Self::ANGULAR_VELOCITY_TO_RPM * torque * delta_time / self.settings.inertia;
        self.clamp_rpm();
    }

    /// Damps the RPM.
    pub fn apply_damping(&mut self, delta_time: f32) {
        self.current_rpm *= std_max(0.0, 1.0 - self.settings.angular_damping * delta_time);
        self.clamp_rpm();
    }

    /// If the engine is idle, so that the vehicle may sleep.
    pub fn allow_sleep(&self) -> bool {
        self.current_rpm <= 1.01 * self.min_rpm
    }

    /// Saves the RPM for a replay.
    pub fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.current_rpm.save_binary_state(stream)
    }

    /// Restores it.
    pub fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.current_rpm.restore_binary_state(&mut StreamIn::without_factory(stream))
    }
}
