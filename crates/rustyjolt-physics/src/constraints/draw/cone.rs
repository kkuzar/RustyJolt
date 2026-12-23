// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::ConeConstraint;
use crate::constraints::DrawTwoBody;
use crate::*;
use rustyjolt_debug::*;
use rustyjolt_math::{Color, acos};

impl DrawTwoBody for ConeConstraint {
    fn draw(&self, renderer: &dyn DebugRenderer, body1: BodyRef, body2: BodyRef) {
        let transform1 = body1.get_center_of_mass_transform();
        let transform2 = body2.get_center_of_mass_transform();

        let p1 = transform1 * self.anchors.point1;
        let p2 = transform2 * self.anchors.point2;

        // Draw constraint
        renderer.draw_marker(p1, Color::RED, 0.1);
        renderer.draw_marker(p2, Color::GREEN, 0.1);

        // Draw twist axis
        let size = self.base.draw_constraint_size;
        renderer.draw_line(p1, p1 + size * transform1.multiply_3x3(self.local_space_twist_axis1), Color::RED);
        renderer.draw_line(p2, p2 + size * transform2.multiply_3x3(self.local_space_twist_axis2), Color::GREEN);
    }

    fn draw_limits(&self, renderer: &dyn DebugRenderer, body1: BodyRef, _: BodyRef) {
        // Get constraint properties in world space
        let transform1 = body1.get_center_of_mass_transform();
        let position1 = transform1 * self.anchors.point1;
        let twist_axis1 = transform1.multiply_3x3(self.local_space_twist_axis1);
        let normal_axis1 = transform1.multiply_3x3(self.local_space_twist_axis1.get_normalized_perpendicular());

        renderer.draw_open_cone(
            position1,
            twist_axis1,
            normal_axis1,
            acos(self.cos_half_cone_angle),
            self.base.draw_constraint_size * self.cos_half_cone_angle,
            Color::PURPLE,
            CastShadow::Off,
            DrawMode::Solid,
        );
    }
}
