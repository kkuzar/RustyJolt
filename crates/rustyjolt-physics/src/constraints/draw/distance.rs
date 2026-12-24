// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))] // Without double precision `RVec3` is `Vec3`

use super::DistanceConstraint;
use crate::constraints::DrawTwoBody;
use crate::*;
use rustyjolt_debug::*;
use rustyjolt_math::{Color, RVec3, Vec3};

impl DrawTwoBody for DistanceConstraint {
    fn draw(&self, renderer: &dyn DebugRenderer, _: BodyRef, _: BodyRef) {
        let (position1, position2) = (self.world_space_position1, self.world_space_position2);

        // Draw constraint
        let delta = Vec3::from(position2 - position1);
        let len = delta.length();
        let end = |distance: f32| position1 + if len > 0.0 { delta * distance / len } else { Vec3::new(0.0, len, 0.0) };
        if len < self.min_distance {
            let real_end_pos: RVec3 = end(self.min_distance);
            renderer.draw_line(position1, position2, Color::GREEN);
            renderer.draw_line(position2, real_end_pos, Color::YELLOW);
        } else if len > self.max_distance {
            let real_end_pos: RVec3 = end(self.max_distance);
            renderer.draw_line(position1, real_end_pos, Color::GREEN);
            renderer.draw_line(real_end_pos, position2, Color::RED);
        } else {
            renderer.draw_line(position1, position2, Color::GREEN);
        }

        // Draw constraint end points
        renderer.draw_marker(position1, Color::WHITE, 0.1);
        renderer.draw_marker(position2, Color::WHITE, 0.1);

        // Draw current length
        let text = format!("{:.2}", f64::from(len)).replace("NaN", "nan");
        renderer.draw_text_3d((position1 + position2) * 0.5, &text, Color::WHITE, 0.5);
    }
}
