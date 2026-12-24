// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::SliderConstraint;
use crate::constraints::DrawTwoBody;
use crate::*;
use rustyjolt_debug::*;
use rustyjolt_math::Color;

impl DrawTwoBody for SliderConstraint {
    fn draw(&self, renderer: &dyn DebugRenderer, body1: BodyRef, body2: BodyRef) {
        let transform1 = body1.get_center_of_mass_transform();
        let transform2 = body2.get_center_of_mass_transform();

        // Transform the local positions into world space
        let slider_axis = transform1.multiply_3x3(self.reference.local_space_slider_axis1);
        let position1 = transform1 * self.reference.local_space_position1;
        let position2 = transform2 * self.reference.local_space_position2;

        // Draw constraint
        renderer.draw_marker(position1, Color::RED, 0.1);
        renderer.draw_marker(position2, Color::GREEN, 0.1);
        renderer.draw_line(position1, position2, Color::GREEN);

        // Draw motor
        if self.motor_state.is_position_motor() {
            renderer.draw_marker(position1 + self.target_position * slider_axis, Color::YELLOW, 1.0);
        }

        if self.motor_state.is_velocity_motor() {
            let relative = body2.get_linear_velocity() - body1.get_linear_velocity();
            let cur_vel = relative.dot(slider_axis) * slider_axis;
            renderer.draw_line(position2, position2 + cur_vel, Color::BLUE);
            let target = position2 + self.target_velocity * slider_axis;
            renderer.draw_arrow(position2 + cur_vel, target, Color::RED, 0.1);
        }
    }

    fn draw_limits(&self, renderer: &dyn DebugRenderer, body1: BodyRef, body2: BodyRef) {
        if self.has_limits {
            let transform1 = body1.get_center_of_mass_transform();
            let transform2 = body2.get_center_of_mass_transform();

            // Transform the local positions into world space
            let slider_axis = transform1.multiply_3x3(self.reference.local_space_slider_axis1);
            let position1 = transform1 * self.reference.local_space_position1;
            let position2 = transform2 * self.reference.local_space_position2;

            // Calculate the limits in world space
            let limits_min = position1 + self.limits_min * slider_axis;
            let limits_max = position1 + self.limits_max * slider_axis;

            renderer.draw_line(limits_min, position1, Color::WHITE);
            renderer.draw_line(position2, limits_max, Color::WHITE);

            renderer.draw_marker(limits_min, Color::WHITE, 0.1);
            renderer.draw_marker(limits_max, Color::WHITE, 0.1);
        }
    }
}
