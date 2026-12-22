// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::unported::NOT_PORTED;
use crate::*;
use rustyjolt_math::Vec3;

impl Shape {
    /// A shape with this scale, also for a scale that [`Self::is_valid_scale`] does not allow: the scale then goes to the
    /// children, and each gets the closest one that it can have. In C++ `ScaleShape`.
    pub fn scale_shape(&self, _scale: Vec3) -> ShapeResult {
        Err(NOT_PORTED)
    }
}
