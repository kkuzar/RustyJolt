// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::SixDOFConstraint;
use crate::constraints::DrawTwoBody;
use crate::*;
use rustyjolt_debug::*;
use rustyjolt_math::{Color, RMat44, Vec3};

impl DrawTwoBody for SixDOFConstraint {
    fn draw(&self, renderer: &dyn DebugRenderer, body1: BodyRef, body2: BodyRef) {
        // Get constraint properties in world space
        let position1 = body1.get_center_of_mass_transform() * self.local_space_position1;
        let rotation1 = body1.get_rotation() * self.constraint_to_body1;
        let rotation2 = body2.get_rotation() * self.constraint_to_body2;
        let size = self.base.draw_constraint_size;

        // Draw constraint orientation
        renderer.draw_coordinate_system(RMat44::rotation_translation(rotation1, position1), size);

        // C++: `mRotationPositionMotorActive`
        let has_position_motor = self.motor_state[EAxis::RotationX as usize..].iter().any(|m| m.is_position_motor());
        if (self.is_rotation_constrained() || has_position_motor) && !self.is_rotation_fully_constrained() {
            // Draw current swing and twist
            let q = self.get_rotation_in_constraint_space(body1, body2);
            let (q_swing, q_twist) = q.get_swing_twist();
            let twist_end = position1 + size * (rotation1 * q_twist).rotate_axis_y();
            renderer.draw_line(position1, twist_end, Color::WHITE);
            let swing_end = position1 + size * (rotation1 * q_swing).rotate_axis_x();
            renderer.draw_line(position1, swing_end, Color::WHITE);
        }

        // Draw target rotation
        let (m_swing, m_twist) = self.target_orientation.get_swing_twist();
        let motor = |axis: EAxis| self.motor_state[axis as usize];
        if motor(EAxis::RotationX).is_position_motor() {
            let end = position1 + size * (rotation1 * m_twist).rotate_axis_y();
            renderer.draw_line(position1, end, Color::YELLOW);
        }
        if motor(EAxis::RotationY).is_position_motor() || motor(EAxis::RotationZ).is_position_motor() {
            let end = position1 + size * (rotation1 * m_swing).rotate_axis_x();
            renderer.draw_line(position1, end, Color::YELLOW);
        }

        // Draw target angular velocity
        let mut target_angular_velocity = Vec3::zero();
        for (i, axis) in [EAxis::RotationX, EAxis::RotationY, EAxis::RotationZ].into_iter().enumerate() {
            if motor(axis).is_velocity_motor() {
                target_angular_velocity.set_component(i, self.target_angular_velocity[i]);
            }
        }
        if target_angular_velocity != Vec3::zero() {
            renderer.draw_arrow(position1, position1 + rotation2 * target_angular_velocity, Color::RED, 0.1);
        }
    }

    fn draw_limits(&self, renderer: &dyn DebugRenderer, body1: BodyRef, _: BodyRef) {
        // Get matrix that transforms from constraint space to world space
        let constraint_body1_to_world = RMat44::rotation_translation(
            body1.get_rotation() * self.constraint_to_body1,
            body1.get_center_of_mass_transform() * self.local_space_position1,
        );
        let size = self.base.draw_constraint_size;

        // Draw limits
        let min = |axis: EAxis| self.limit_min[axis as usize];
        let max = |axis: EAxis| self.limit_max[axis as usize];
        if self.swing_twist_part.get_swing_type() == ESwingType::Pyramid {
            renderer.draw_swing_pyramid_limits(
                constraint_body1_to_world,
                min(EAxis::RotationY),
                max(EAxis::RotationY),
                min(EAxis::RotationZ),
                max(EAxis::RotationZ),
                size,
                Color::GREEN,
                CastShadow::Off,
                DrawMode::Solid,
            );
        } else {
            renderer.draw_swing_cone_limits(
                constraint_body1_to_world,
                max(EAxis::RotationY),
                max(EAxis::RotationZ),
                size,
                Color::GREEN,
                CastShadow::Off,
                DrawMode::Solid,
            );
        }
        renderer.draw_pie(
            constraint_body1_to_world.get_translation(),
            size,
            constraint_body1_to_world.get_axis_x(),
            constraint_body1_to_world.get_axis_y(),
            min(EAxis::RotationX),
            max(EAxis::RotationX),
            Color::PURPLE,
            CastShadow::Off,
            DrawMode::Solid,
        );
    }
}
