// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleTransmission.h`.

use crate::StateRecorder;
use crate::bits::binary_enum;
use rustyjolt_math::std_max;
use rustyjolt_stream::{BinaryState, StreamIn, binary_state, enum_attribute, rtti};
use std::io::Result;
use std::ops::{Deref, DerefMut};

/// How gears are shifted.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ETransmissionMode {
    /// The transmission shifts by itself.
    #[default]
    Auto,
    /// The driver shifts with [`VehicleTransmission::set`].
    Manual,
}

binary_enum!(ETransmissionMode { Auto, Manual });
enum_attribute!(ETransmissionMode { Auto, Manual });

/// The properties of a gear box.
#[derive(Clone, Debug)]
pub struct VehicleTransmissionSettings {
    /// How to switch gears.
    pub mode: ETransmissionMode,
    /// The ratio between engine and gear box of each forward gear, the first gear first.
    pub gear_ratios: Vec<f32>,
    /// The same for the reverse gears. They are negative.
    pub reverse_gear_ratios: Vec<f32>,
    /// How long a shift takes (s), only in auto mode.
    pub switch_time: f32,
    /// How long it takes to release the clutch (s), only in auto mode.
    pub clutch_release_time: f32,
    /// How long to wait after the clutch was released before the next shift (s), only in auto mode.
    pub switch_latency: f32,
    /// Above this RPM the transmission shifts up, only in auto mode.
    pub shift_up_rpm: f32,
    /// Below this RPM it shifts down, only in auto mode.
    pub shift_down_rpm: f32,
    /// The torque of the clutch is this times the difference of the velocities of engine and wheels (k m^2 s^-1).
    pub clutch_strength: f32,
}

impl Default for VehicleTransmissionSettings {
    fn default() -> Self {
        Self {
            mode: ETransmissionMode::Auto,
            gear_ratios: vec![2.66, 1.78, 1.3, 1.0, 0.74],
            reverse_gear_ratios: vec![-2.90],
            switch_time: 0.5,
            clutch_release_time: 0.3,
            switch_latency: 0.5,
            shift_up_rpm: 4000.0,
            shift_down_rpm: 2000.0,
            clutch_strength: 10.0,
        }
    }
}

binary_state!(VehicleTransmissionSettings {
    mode,
    gear_ratios,
    reverse_gear_ratios,
    switch_time,
    clutch_release_time,
    switch_latency,
    shift_up_rpm,
    shift_down_rpm,
    clutch_strength,
});
rtti!(VehicleTransmissionSettings, "VehicleTransmissionSettings" {
    "mMode": mode, "mGearRatios": gear_ratios, "mReverseGearRatios": reverse_gear_ratios, "mSwitchTime": switch_time,
    "mClutchReleaseTime": clutch_release_time, "mSwitchLatency": switch_latency, "mShiftUpRPM": shift_up_rpm,
    "mShiftDownRPM": shift_down_rpm, "mClutchStrength": clutch_strength,
});

/// A gear box with its current gear.
#[derive(Clone, Debug)]
pub struct VehicleTransmission {
    /// The properties. C++ derives the transmission from them.
    pub settings: VehicleTransmissionSettings,
    current_gear: i32,
    clutch_friction: f32,
    gear_switch_time_left: f32,
    clutch_release_time_left: f32,
    gear_switch_latency_time_left: f32,
}

impl Deref for VehicleTransmission {
    type Target = VehicleTransmissionSettings;

    fn deref(&self) -> &VehicleTransmissionSettings {
        &self.settings
    }
}

impl DerefMut for VehicleTransmission {
    fn deref_mut(&mut self) -> &mut VehicleTransmissionSettings {
        &mut self.settings
    }
}

impl Default for VehicleTransmission {
    fn default() -> Self {
        Self::new(VehicleTransmissionSettings::default())
    }
}

impl VehicleTransmission {
    /// A transmission in neutral.
    pub fn new(settings: VehicleTransmissionSettings) -> Self {
        Self {
            settings,
            current_gear: 0,
            clutch_friction: 1.0,
            gear_switch_time_left: 0.0,
            clutch_release_time_left: 0.0,
            gear_switch_latency_time_left: 0.0,
        }
    }

    /// The input of the driver in manual mode: the gear (-1 = first reverse gear, 0 = neutral, 1 = first gear) and the
    /// friction of the clutch in [0, 1].
    pub fn set(&mut self, current_gear: i32, clutch_friction: f32) {
        self.current_gear = current_gear;
        self.clutch_friction = clutch_friction;
    }

    /// In auto mode, shifts and moves the clutch. `forward_input` is > 0 to drive forward and < 0 to drive backward.
    /// `can_shift_up` is false for example when wheels slip.
    pub fn update(&mut self, delta_time: f32, current_rpm: f32, forward_input: f32, can_shift_up: bool) {
        if self.settings.mode != ETransmissionMode::Auto {
            return;
        }

        let old_gear = self.current_gear;
        if self.current_gear == 0 || forward_input * (self.current_gear as f32) < 0.0 {
            // In neutral, or a change between forward and reverse
            self.current_gear = if forward_input > 0.0 {
                1
            } else if forward_input < 0.0 {
                -1
            } else {
                0
            };
        } else if self.gear_switch_latency_time_left == 0.0 {
            if can_shift_up && current_rpm > self.settings.shift_up_rpm {
                if self.current_gear < 0 {
                    if self.current_gear > -(self.settings.reverse_gear_ratios.len() as i32) {
                        self.current_gear -= 1;
                    }
                } else if self.current_gear < self.settings.gear_ratios.len() as i32 {
                    self.current_gear += 1;
                }
            } else if current_rpm < self.settings.shift_down_rpm {
                if self.current_gear < 0 {
                    let max_gear = if forward_input != 0.0 { -1 } else { 0 };
                    if self.current_gear < max_gear {
                        self.current_gear += 1;
                    }
                } else {
                    let min_gear = if forward_input != 0.0 { 1 } else { 0 };
                    if self.current_gear > min_gear {
                        self.current_gear -= 1;
                    }
                }
            }
        }

        if old_gear != self.current_gear {
            self.gear_switch_time_left = if old_gear != 0 { self.settings.switch_time } else { 0.0 };
            self.clutch_release_time_left = self.settings.clutch_release_time;
            self.gear_switch_latency_time_left = self.settings.switch_latency;
            self.clutch_friction = 0.0;
        } else if self.gear_switch_time_left > 0.0 {
            self.gear_switch_time_left = std_max(0.0, self.gear_switch_time_left - delta_time);
            self.clutch_friction = 0.0;
        } else if self.clutch_release_time_left > 0.0 {
            // After a shift the clutch is released slowly
            self.clutch_release_time_left = std_max(0.0, self.clutch_release_time_left - delta_time);
            self.clutch_friction = 1.0 - self.clutch_release_time_left / self.settings.clutch_release_time;
        } else {
            self.clutch_friction = 1.0;
            self.gear_switch_latency_time_left = std_max(0.0, self.gear_switch_latency_time_left - delta_time);
        }
    }

    /// -1 = first reverse gear, 0 = neutral, 1 = first gear.
    pub fn get_current_gear(&self) -> i32 {
        self.current_gear
    }

    /// The friction of the clutch: 0 is none, 1 is full.
    pub fn get_clutch_friction(&self) -> f32 {
        self.clutch_friction
    }

    /// If the automatic transmission is shifting.
    pub fn is_switching_gear(&self) -> bool {
        self.gear_switch_time_left > 0.0
    }

    /// The ratio between engine and differential. 0 in neutral, and for a gear that does not exist, which C++ does not
    /// allow.
    pub fn get_current_ratio(&self) -> f32 {
        let ratios =
            if self.current_gear < 0 { &self.settings.reverse_gear_ratios } else { &self.settings.gear_ratios };
        let index = (self.current_gear.unsigned_abs() as usize).wrapping_sub(1);
        ratios.get(index).copied().unwrap_or(0.0)
    }

    /// If no shift is in progress, so that the vehicle may sleep.
    pub fn allow_sleep(&self) -> bool {
        self.gear_switch_time_left <= 0.0
            && self.clutch_release_time_left <= 0.0
            && self.gear_switch_latency_time_left <= 0.0
    }

    /// Saves the gear and the clutch for a replay.
    pub fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.current_gear.save_binary_state(stream)?;
        self.clutch_friction.save_binary_state(stream)?;
        self.gear_switch_time_left.save_binary_state(stream)?;
        self.clutch_release_time_left.save_binary_state(stream)?;
        self.gear_switch_latency_time_left.save_binary_state(stream)
    }

    /// Restores them.
    pub fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        let stream = &mut StreamIn::without_factory(stream);
        self.current_gear.restore_binary_state(stream)?;
        self.clutch_friction.restore_binary_state(stream)?;
        self.gear_switch_time_left.restore_binary_state(stream)?;
        self.clutch_release_time_left.restore_binary_state(stream)?;
        self.gear_switch_latency_time_left.restore_binary_state(stream)
    }
}
