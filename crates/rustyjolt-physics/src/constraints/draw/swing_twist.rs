// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::SwingTwistConstraint;
use crate::constraints::DrawTwoBody;
use crate::*;
use rustyjolt_debug::*;
use rustyjolt_math::{Color, RMat44};

impl DrawTwoBody for SwingTwistConstraint {
    fn draw(&self, renderer: &dyn DebugRenderer, body1: BodyRef, body2: BodyRef) {
        // Get constraint properties in world space
        let transform1 = body1.get_center_of_mass_transform();
        let position1 = transform1 * self.local_space_position1;
        let rotation1 = body1.get_rotation() * self.constraint_to_body1;
        let rotation2 = body2.get_rotation() * self.constraint_to_body2;
        let size = self.base.draw_constraint_size;

        // Draw constraint orientation
        renderer.draw_coordinate_system(RMat44::rotation_translation(rotation1, position1), size);

        // Draw current swing and twist
        let q = self.get_rotation_in_constraint_space(body1, body2);
        let (q_swing, q_twist) = q.get_swing_twist();
        renderer.draw_line(position1, position1 + size * (rotation1 * q_twist).rotate_axis_y(), Color::WHITE);
        renderer.draw_line(position1, position1 + size * (rotation1 * q_swing).rotate_axis_x(), Color::WHITE);

        if self.swing_motor_state.is_velocity_motor() || self.twist_motor_state.is_velocity_motor() {
            // Draw target angular velocity
            let end = position1 + rotation2 * self.target_angular_velocity;
            renderer.draw_arrow(position1, end, Color::RED, 0.1);
        }
        if self.swing_motor_state.is_position_motor() || self.twist_motor_state.is_position_motor() {
            // Draw motor swing and twist
            let (swing, twist) = self.target_orientation.get_swing_twist();
            let twist_end = position1 + size * (rotation1 * twist).rotate_axis_y();
            renderer.draw_line(position1, twist_end, Color::YELLOW);
            let swing_end = position1 + size * (rotation1 * swing).rotate_axis_x();
            renderer.draw_line(position1, swing_end, Color::CYAN);
        }
    }

    fn draw_limits(&self, renderer: &dyn DebugRenderer, body1: BodyRef, _: BodyRef) {
        // Get matrix that transforms from constraint space to world space
        let constraint_to_world = RMat44::rotation_translation(
            body1.get_rotation() * self.constraint_to_body1,
            body1.get_center_of_mass_transform() * self.local_space_position1,
        );
        let size = self.base.draw_constraint_size;

        // Draw limits
        if self.swing_twist_part.get_swing_type() == ESwingType::Pyramid {
            renderer.draw_swing_pyramid_limits(
                constraint_to_world,
                -self.plane_half_cone_angle,
                self.plane_half_cone_angle,
                -self.normal_half_cone_angle,
                self.normal_half_cone_angle,
                size,
                Color::GREEN,
                CastShadow::Off,
                DrawMode::Solid,
            );
        } else {
            renderer.draw_swing_cone_limits(
                constraint_to_world,
                self.plane_half_cone_angle,
                self.normal_half_cone_angle,
                size,
                Color::GREEN,
                CastShadow::Off,
                DrawMode::Solid,
            );
        }
        renderer.draw_pie(
            constraint_to_world.get_translation(),
            size,
            constraint_to_world.get_axis_x(),
            constraint_to_world.get_axis_y(),
            self.twist_min_angle,
            self.twist_max_angle,
            Color::PURPLE,
            CastShadow::Off,
            DrawMode::Solid,
        );
    }
}
