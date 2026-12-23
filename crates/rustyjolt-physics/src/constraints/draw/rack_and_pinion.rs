// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::RackAndPinionConstraint;
use crate::constraints::DrawTwoBody;
use crate::*;
use rustyjolt_debug::*;
use rustyjolt_math::Color;

impl DrawTwoBody for RackAndPinionConstraint {
    fn draw(&self, renderer: &dyn DebugRenderer, body1: BodyRef, body2: BodyRef) {
        let transform1 = body1.get_center_of_mass_transform();
        let transform2 = body2.get_center_of_mass_transform();

        // Draw constraint axis
        renderer.draw_arrow(transform1.get_translation(), transform1 * self.local_space_hinge_axis, Color::GREEN, 0.01);
        renderer.draw_arrow(transform2.get_translation(), transform2 * self.local_space_slider_axis, Color::BLUE, 0.01);
    }
}
