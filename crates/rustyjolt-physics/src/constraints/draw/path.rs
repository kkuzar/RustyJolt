// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::PathConstraint;
use crate::constraints::DrawTwoBody;
use crate::*;
use rustyjolt_debug::*;
use rustyjolt_math::{Color, RMat44, RVec3, Vec3};

/// Draws the line from the point before to this one, with the normal and the binormal.
fn draw_path_segment(renderer: &dyn DebugRenderer, transform: RMat44, previous: RVec3, point: PathPoint) -> RVec3 {
    let position = transform * point.position;
    let normal = transform.multiply_3x3(point.normal);
    let binormal = transform.multiply_3x3(point.binormal);
    renderer.draw_line(previous, position, Color::WHITE);
    renderer.draw_arrow(position, position + 0.1 * normal, Color::RED, 0.02);
    renderer.draw_arrow(position, position + 0.1 * binormal, Color::GREEN, 0.02);
    position
}

impl dyn PathConstraintPath {
    /// Draws the path. C++: `DrawPath`.
    pub fn draw_path(&self, renderer: &dyn DebugRenderer, base_transform: RMat44) {
        // Calculate first point
        let mut previous = base_transform * self.get_point_on_path(0.0).position;

        let t_max = self.get_path_max_fraction();

        // Draw the segments
        let mut t = 0.1_f32;
        while t < t_max {
            previous = draw_path_segment(renderer, base_transform, previous, self.get_point_on_path(t));
            t += 0.1;
        }

        // Draw last point
        draw_path_segment(renderer, base_transform, previous, self.get_point_on_path(t_max));
    }
}

impl DrawTwoBody for PathConstraint {
    fn draw(&self, renderer: &dyn DebugRenderer, body1: BodyRef, body2: BodyRef) {
        let Some(path) = self.path.as_deref() else { return };

        // Draw the path in world space
        let path_to_world = body1.get_center_of_mass_transform() * self.path_to_body1;
        path.draw_path(renderer, path_to_world);

        // Draw anchor point of both bodies in world space
        let x1 = body1.get_center_of_mass_position() + self.r1;
        let x2 = body2.get_center_of_mass_position() + self.r2;
        renderer.draw_marker(x1, Color::YELLOW, 0.1);
        renderer.draw_marker(x2, Color::YELLOW, 0.1);
        renderer.draw_arrow(x1, x1 + self.tangent, Color::BLUE, 0.1);
        renderer.draw_arrow(x1, x1 + self.normal, Color::RED, 0.1);
        renderer.draw_arrow(x1, x1 + self.binormal, Color::GREEN, 0.1);
        let text = format!("{:.1}", f64::from(self.path_fraction)).replace("NaN", "nan");
        renderer.draw_text_3d(x1, &text, Color::WHITE, 0.5);

        // Draw motor
        if self.position_motor_state.is_position_motor() {
            // Draw target marker
            let position: Vec3 = path.get_point_on_path(self.target_path_fraction).position;
            renderer.draw_marker(path_to_world * position, Color::YELLOW, 1.0);
        }

        if self.position_motor_state.is_velocity_motor() {
            let position = body2.get_center_of_mass_position() + self.r2;
            let target = position + self.tangent * self.target_velocity;
            renderer.draw_arrow(position, target, Color::RED, 0.1);
        }
    }
}
