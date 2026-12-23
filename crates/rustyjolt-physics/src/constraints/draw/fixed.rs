// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::FixedConstraint;
use crate::constraints::DrawTwoBody;
use crate::*;
use rustyjolt_debug::*;
use rustyjolt_math::Color;

impl DrawTwoBody for FixedConstraint {
    fn draw(&self, renderer: &dyn DebugRenderer, body1: BodyRef, body2: BodyRef) {
        let com1 = body1.get_center_of_mass_transform();
        let com2 = body2.get_center_of_mass_transform();

        let anchor1 = com1 * self.anchors.point1;
        let anchor2 = com2 * self.anchors.point2;

        // Draw constraint
        renderer.draw_line(com1.get_translation(), anchor1, Color::GREEN);
        renderer.draw_line(com2.get_translation(), anchor2, Color::BLUE);
    }
}
