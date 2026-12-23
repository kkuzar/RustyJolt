// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleTrack.h`.

use crate::StateRecorder;
use rustyjolt_stream::{BinaryState, StreamIn, binary_state, rtti};
use std::io::Result;
use std::ops::{Deref, DerefMut};

/// The side of the vehicle of a track.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum ETrackSide {
    Left,
    Right,
}

/// The properties of a tank track.
#[derive(Clone, Debug)]
pub struct VehicleTrackSettings {
    /// The wheel of the track that the engine drives. C++ has no default.
    pub driven_wheel: u32,
    /// The indices of the wheels in this track, with the driven wheel.
    pub wheels: Vec<u32>,
    /// The moment of inertia (kg m^2) of the track and its wheels, as seen on the driven wheel.
    pub inertia: f32,
    /// dw/dt = -c * w, as seen on the driven wheel.
    pub angular_damping: f32,
    /// The largest torque (Nm) of the brakes on the driven wheel.
    pub max_brake_torque: f32,
    /// The ratio between the rotation speeds of gear box and driven wheel.
    pub differential_ratio: f32,
}

impl Default for VehicleTrackSettings {
    fn default() -> Self {
        Self {
            driven_wheel: 0,
            wheels: Vec::new(),
            inertia: 10.0,
            angular_damping: 0.5,
            max_brake_torque: 15000.0,
            differential_ratio: 6.0,
        }
    }
}

binary_state!(VehicleTrackSettings {
    driven_wheel,
    wheels,
    inertia,
    angular_damping,
    max_brake_torque,
    differential_ratio,
});
rtti!(VehicleTrackSettings, "VehicleTrackSettings" {
    "mDrivenWheel": driven_wheel, "mWheels": wheels, "mInertia": inertia, "mAngularDamping": angular_damping,
    "mMaxBrakeTorque": max_brake_torque, "mDifferentialRatio": differential_ratio,
});

/// A tank track with its velocity.
#[derive(Clone, Debug, Default)]
pub struct VehicleTrack {
    /// The properties. C++ derives the track from them.
    pub settings: VehicleTrackSettings,
    /// The angular velocity of the driven wheel, which gives the speed of the track.
    pub angular_velocity: f32,
}

/// The left and the right track, see [`ETrackSide`].
pub type VehicleTracks = [VehicleTrack; 2];

impl Deref for VehicleTrack {
    type Target = VehicleTrackSettings;

    fn deref(&self) -> &VehicleTrackSettings {
        &self.settings
    }
}

impl DerefMut for VehicleTrack {
    fn deref_mut(&mut self) -> &mut VehicleTrackSettings {
        &mut self.settings
    }
}

impl VehicleTrack {
    /// Saves the velocity for a replay.
    pub fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.angular_velocity.save_binary_state(stream)
    }

    /// Restores it.
    pub fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.angular_velocity.restore_binary_state(&mut StreamIn::without_factory(stream))
    }
}
