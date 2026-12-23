// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleConstraintSettings`.

use crate::*;
use rustyjolt_math::{JPH_PI, Vec3};
use std::sync::Arc;

/// Settings of a [`VehicleConstraint`].
#[derive(Clone)]
pub struct VehicleConstraintSettings {
    /// The base class of C++.
    pub base: ConstraintSettingsBase,
    /// The up direction in the space of the body.
    pub up: Vec3,
    /// The forward direction in the space of the body.
    pub forward: Vec3,
    /// The largest angle (rad) between `up` and the world up direction. Pi turns the limit off.
    pub max_pitch_roll_angle: f32,
    /// The wheels.
    pub wheels: Vec<Arc<dyn WheelSettings>>,
    /// The anti-roll bars.
    pub anti_roll_bars: VehicleAntiRollBars,
    /// The controller. A vehicle needs one.
    pub controller: Option<Arc<dyn VehicleControllerSettings>>,
}

impl Default for VehicleConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            up: Vec3::axis_y(),
            forward: Vec3::axis_z(),
            max_pitch_roll_angle: JPH_PI,
            wheels: Vec::new(),
            anti_roll_bars: Vec::new(),
            controller: None,
        }
    }
}
