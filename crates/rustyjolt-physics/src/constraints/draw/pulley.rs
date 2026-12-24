// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::PulleyConstraint;
use crate::constraints::DrawTwoBody;
use crate::*;
use rustyjolt_debug::*;
use rustyjolt_math::Color;

impl DrawTwoBody for PulleyConstraint {
    fn draw(&self, renderer: &dyn DebugRenderer, _: BodyRef, _: BodyRef) {
        // Color according to length vs min/max length
        let current_length = self.get_current_length();
        let color = if current_length < self.min_length {
            Color::YELLOW
        } else if current_length > self.max_length {
            Color::RED
        } else {
            Color::GREEN
        };

        // Draw constraint
        renderer.draw_line(self.world_space_position1, self.fixed_position1, color);
        renderer.draw_line(self.fixed_position1, self.fixed_position2, color);
        renderer.draw_line(self.fixed_position2, self.world_space_position2, color);

        // Draw current length
        let text = format!("{:.2}", f64::from(current_length)).replace("NaN", "nan");
        let middle = (self.fixed_position1 + self.fixed_position2) * 0.5;
        renderer.draw_text_3d(middle, &text, Color::WHITE, 0.5);
    }
}
