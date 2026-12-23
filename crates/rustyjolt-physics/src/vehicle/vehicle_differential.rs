// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleDifferential.h`.

use rustyjolt_math::{std_max, std_min};
use rustyjolt_stream::{binary_state, rtti};

/// A differential: it splits the torque of the engine over two wheels.
#[derive(Clone, Copy, Debug)]
pub struct VehicleDifferentialSettings {
    /// The index of the left wheel, -1 for none.
    pub left_wheel: i32,
    /// The index of the right wheel, -1 for none.
    pub right_wheel: i32,
    /// The ratio between the rotation speeds of gear box and wheels.
    pub differential_ratio: f32,
    /// How the torque is split: 0 = all left, 0.5 = center, 1 = all right.
    pub left_right_split: f32,
    /// When the ratio of the larger and the smaller wheel speed exceeds this, all torque goes to the slower wheel.
    /// Larger than 1; `f32::MAX` is an open differential.
    pub limited_slip_ratio: f32,
    /// The part of the torque of the engine for this differential. The sum over all differentials is 1.
    pub engine_torque_ratio: f32,
}

impl Default for VehicleDifferentialSettings {
    fn default() -> Self {
        Self {
            left_wheel: -1,
            right_wheel: -1,
            differential_ratio: 3.42,
            left_right_split: 0.5,
            limited_slip_ratio: 1.4,
            engine_torque_ratio: 1.0,
        }
    }
}

binary_state!(VehicleDifferentialSettings {
    left_wheel,
    right_wheel,
    differential_ratio,
    left_right_split,
    limited_slip_ratio,
    engine_torque_ratio,
});
rtti!(VehicleDifferentialSettings, "VehicleDifferentialSettings" {
    "mLeftWheel": left_wheel, "mRightWheel": right_wheel, "mDifferentialRatio": differential_ratio,
    "mLeftRightSplit": left_right_split, "mLimitedSlipRatio": limited_slip_ratio,
    "mEngineTorqueRatio": engine_torque_ratio,
});

impl VehicleDifferentialSettings {
    /// The fractions of the torque for the left and the right wheel, from their angular velocities (rad/s).
    pub fn calculate_torque_ratio(&self, left_angular_velocity: f32, right_angular_velocity: f32) -> (f32, f32) {
        let mut left = 1.0 - self.left_right_split;
        let mut right = self.left_right_split;

        if self.limited_slip_ratio < f32::MAX {
            debug_assert!(self.limited_slip_ratio > 1.0);

            // The smallest velocity prevents a division by zero. The direction of the rotation is ignored
            let omega_l = std_max(1.0e-3, left_angular_velocity.abs());
            let omega_r = std_max(1.0e-3, right_angular_velocity.abs());
            let omega_min = std_min(omega_l, omega_r);
            let omega_max = std_max(omega_l, omega_r);

            // 0 when the wheels turn at the same rate, 1 at the limited slip ratio
            let alpha = std_min((omega_max / omega_min - 1.0) / (self.limited_slip_ratio - 1.0), 1.0);
            debug_assert!(alpha >= 0.0);
            let one_min_alpha = 1.0 - alpha;

            if omega_l < omega_r {
                left = left * one_min_alpha + alpha;
                right *= one_min_alpha;
            } else {
                left *= one_min_alpha;
                right = right * one_min_alpha + alpha;
            }
        }

        debug_assert!((left + right - 1.0).abs() < 1.0e-6);
        (left, right)
    }
}
