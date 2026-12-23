// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleAntiRollBar.h`.

use rustyjolt_stream::{binary_state, rtti};

/// A stiff spring between two wheels that reduces the roll in corners.
#[derive(Clone, Copy, Debug)]
pub struct VehicleAntiRollBar {
    /// The index of the left wheel.
    pub left_wheel: i32,
    /// The index of the right wheel.
    pub right_wheel: i32,
    /// The spring constant (N/m), 0 to disable the bar.
    pub stiffness: f32,
}

impl Default for VehicleAntiRollBar {
    fn default() -> Self {
        Self { left_wheel: 0, right_wheel: 1, stiffness: 1000.0 }
    }
}

binary_state!(VehicleAntiRollBar { left_wheel, right_wheel, stiffness });
rtti!(VehicleAntiRollBar, "VehicleAntiRollBar" {
    "mLeftWheel": left_wheel, "mRightWheel": right_wheel, "mStiffness": stiffness,
});

/// The anti-roll bars of a vehicle.
pub type VehicleAntiRollBars = Vec<VehicleAntiRollBar>;
