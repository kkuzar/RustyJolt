// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::HingeConstraint;
use crate::constraints::DrawTwoBody;
use crate::*;
use rustyjolt_debug::*;
use rustyjolt_math::Color;

impl DrawTwoBody for HingeConstraint {
    fn draw(&self, renderer: &dyn DebugRenderer, body1: BodyRef, body2: BodyRef) {
        let transform1 = body1.get_center_of_mass_transform();
        let transform2 = body2.get_center_of_mass_transform();
        let size = self.base.draw_constraint_size;

        // Draw constraint
        let constraint_pos1 = transform1 * self.local_space_position1;
        renderer.draw_marker(constraint_pos1, Color::RED, 0.1);
        let axis_end1 = self.local_space_position1 + size * self.reference.local_space_hinge_axis1;
        renderer.draw_line(constraint_pos1, transform1 * axis_end1, Color::RED);

        let constraint_pos2 = transform2 * self.local_space_position2;
        renderer.draw_marker(constraint_pos2, Color::GREEN, 0.1);
        let axis_end2 = self.local_space_position2 + size * self.local_space_hinge_axis2;
        renderer.draw_line(constraint_pos2, transform2 * axis_end2, Color::GREEN);
        let normal_end2 = self.local_space_position2 + size * self.local_space_normal_axis2;
        renderer.draw_line(constraint_pos2, transform2 * normal_end2, Color::WHITE);
    }

    fn draw_limits(&self, renderer: &dyn DebugRenderer, body1: BodyRef, _: BodyRef) {
        if self.has_limits && self.limits_max > self.limits_min {
            // Get constraint properties in world space
            let transform1 = body1.get_center_of_mass_transform();
            let position1 = transform1 * self.local_space_position1;
            let hinge_axis1 = transform1.multiply_3x3(self.reference.local_space_hinge_axis1);
            let normal_axis1 = transform1.multiply_3x3(self.local_space_normal_axis1);

            renderer.draw_pie(
                position1,
                self.base.draw_constraint_size,
                hinge_axis1,
                normal_axis1,
                self.limits_min,
                self.limits_max,
                Color::PURPLE,
                CastShadow::Off,
                DrawMode::Solid,
            );
        }
    }
}
