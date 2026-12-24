// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What a step draws: the debug drawing inside `PhysicsSystem`, `ContactConstraintManager` and
//! `ManifoldBetweenTwoFaces` of C++. C++ draws with `DebugRenderer::sInstance`, here the system has the renderer.

use crate::contact_solver::{Points, point};
use crate::*;
use rustyjolt_debug::{DebugRenderer, DrawSwitches};
use rustyjolt_math::{Color, RMat44, RVec3, Vec3};
use std::sync::Arc;

/// The renderer and the switches that a step uses. With several threads the order of the calls is not fixed.
pub(crate) struct StepDraw {
    pub renderer: Arc<dyn DebugRenderer>,
    pub switches: DrawSwitches,
}

/// A contact constraint, for [`StepDraw::contact`]. The points are in the space of their body.
pub(crate) struct DrawnContact<'a> {
    pub local: &'a [Points; 2],
    pub num_points: usize,
    /// The impulses of the last step, of each point and of the friction.
    pub lambdas: [f32; 4],
    pub friction_lambdas: [f32; 3],
    pub combined_friction: f32,
    pub normal: Vec3,
}

impl StepDraw {
    fn renderer(&self) -> &(dyn DebugRenderer + 'static) {
        &*self.renderer
    }

    /// C++: `ContactConstraint::Draw`.
    pub fn contact(&self, body1: BodyRef, body2: BodyRef, contact: &DrawnContact, color: Color) {
        let count = contact.num_points;
        if !self.switches.contact_manifolds || count == 0 {
            return;
        }
        let renderer = self.renderer();
        let (transform1, transform2) = (body1.get_center_of_mass_transform(), body2.get_center_of_mass_transform());
        let [local1, local2] = contact.local;
        // Without friction C++ sets its impulses to 0, and with one point that around the normal
        let parts = if count > 1 { 3 } else { 2 };
        let has_friction =
            contact.combined_friction > 0.0 && contact.friction_lambdas[..parts].iter().any(|&l| l != 0.0);
        let mut previous = transform1 * point(local1, count - 1);
        for i in 0..count {
            let radius = if contact.lambdas[i] == 0.0 && !has_friction { 0.1 } else { 0.2 };
            let next = transform1 * point(local1, i);
            renderer.draw_marker(next, Color::CYAN, radius);
            renderer.draw_marker(transform2 * point(local2, i), Color::PURPLE, radius);
            renderer.draw_arrow(previous, next, color, 0.05);
            previous = next;
        }
        let start = transform1 * point(local1, 0);
        renderer.draw_arrow(start, start + contact.normal, Color::RED, 0.05);
        let tangent1 = contact.normal.get_normalized_perpendicular();
        renderer.draw_line(start, start + tangent1, Color::GREEN);
        renderer.draw_line(start, start + contact.normal.cross(tangent1), Color::BLUE);
    }

    /// The hit of a collision, at the start of `ManifoldBetweenTwoFaces`.
    pub fn contact_point(&self, center_of_mass: RVec3, point1: Vec3, point2: Vec3, penetration_axis: Vec3) {
        if !self.switches.contact_point {
            return;
        }
        let renderer = self.renderer();
        let (point1, point2) = (center_of_mass + point1, center_of_mass + point2);
        renderer.draw_marker(point1, Color::RED, 0.1);
        renderer.draw_marker(point2, Color::GREEN, 0.1);
        renderer.draw_arrow(point1, point1 + penetration_axis.normalized(), Color::RED, 0.05);
    }

    /// The faces of `ManifoldBetweenTwoFaces`, and the points `new_points` that stay after the distance check.
    pub fn supporting_faces(
        &self,
        center_of_mass: RVec3,
        clipped_face: &[Vec3],
        [face1, face2]: [&[Vec3]; 2],
        (plane_origin, plane_normal): (Vec3, Vec3),
        new_points: (&[Vec3], &[Vec3]),
    ) {
        if !self.switches.supporting_faces {
            return;
        }
        let renderer = self.renderer();
        let transform = RMat44::translation(center_of_mass);
        renderer.draw_wire_polygon(transform, clipped_face, Color::ORANGE, 0.0);
        renderer.draw_wire_polygon(transform, face1, Color::RED, 0.05);
        renderer.draw_wire_polygon(transform, face2, Color::GREEN, 0.05);
        let length = plane_normal.length();
        if length > 0.0 {
            let origin = center_of_mass + plane_origin;
            renderer.draw_arrow(origin, origin + plane_normal / length, Color::YELLOW, 0.05);
        }
        for (&point1, &point2) in new_points.0.iter().zip(new_points.1) {
            renderer.draw_marker(center_of_mass + point1, Color::YELLOW, 0.1);
            renderer.draw_marker(center_of_mass + point2, Color::ORANGE, 0.1);
        }
    }

    /// The points of `PruneContactPoints` before and after: `keep` are the places that stay.
    pub fn contact_point_reduction(&self, center_of_mass: RVec3, points1: &[Vec3], keep: [Option<usize>; 4]) {
        if !self.switches.contact_point_reduction {
            return;
        }
        let renderer = self.renderer();
        renderer.draw_wire_polygon(RMat44::translation(center_of_mass), points1, Color::ORANGE, 0.05);
        // The first and the third are the primary axis, and they always exist
        let [Some(first), _, Some(third), _] = keep else { return };
        let (from, to) = (center_of_mass + points1[first], center_of_mass + points1[third]);
        renderer.draw_arrow(from, to, Color::RED, 0.05);
        for i in keep.into_iter().flatten() {
            renderer.draw_marker(center_of_mass + points1[i], Color::GREEN, 0.1);
        }
    }

    fn cast_shape(&self, body: BodyRef, transform: RMat44, color: Color) {
        let settings =
            ShapeDrawSettings { color, use_material_colors: false, wireframe: true, switches: self.switches };
        body.get_shape().draw(self.renderer(), transform, Vec3::one(), &settings);
    }

    /// The start and the end of a linear cast.
    pub fn linear_cast(&self, body: BodyRef, delta_position: Vec3) {
        if !self.switches.motion_quality_linear_cast {
            return;
        }
        let com = body.get_center_of_mass_transform();
        self.cast_shape(body, com, Color::GREEN);
        let from = com.get_translation();
        self.renderer().draw_arrow(from, from + delta_position, Color::GREEN, 0.1);
        self.cast_shape(body, com.post_translated(delta_position), Color::RED);
    }

    /// Where a linear cast hit.
    #[allow(clippy::too_many_arguments, reason = "as the function of C++")]
    pub fn linear_cast_hit(
        &self,
        body: BodyRef,
        delta_position: Vec3,
        [fraction, fraction_plus_slop]: [f32; 2],
        contact_point: RVec3,
        contact_normal: Vec3,
        [linear_velocity, angular_velocity]: [Vec3; 2],
    ) {
        if !self.switches.motion_quality_linear_cast {
            return;
        }
        let com = body.get_center_of_mass_transform();
        let collision = com.post_translated(fraction * delta_position);
        self.cast_shape(body, collision, Color::YELLOW);
        self.cast_shape(body, com.post_translated(fraction_plus_slop * delta_position), Color::ORANGE);
        let renderer = self.renderer();
        renderer.draw_arrow(contact_point, contact_point - contact_normal, Color::YELLOW, 0.1);
        let from = collision.get_translation();
        renderer.draw_arrow(from, from + linear_velocity, Color::ORANGE, 0.1);
        renderer.draw_arrow(from, from + angular_velocity, Color::PURPLE, 0.1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustyjolt_debug::{Command, DebugRendererRecorder};

    /// The size of the marker of a contact point shows if the last step pushed there. C++ takes the friction into
    /// account only when the contact has friction, and around the normal only with more than one point.
    #[test]
    fn the_marker_of_a_contact_point_follows_the_impulses() {
        let radius = |num_points, friction_lambdas, combined_friction| {
            let renderer = Arc::new(DebugRendererRecorder::new());
            let switches = DrawSwitches { contact_manifolds: true, ..DrawSwitches::default() };
            let draw = StepDraw { renderer: renderer.clone(), switches };
            let local = [Points::default(), Points::default()];
            let contact = DrawnContact {
                local: &local,
                num_points,
                lambdas: [0.0; 4],
                friction_lambdas,
                combined_friction,
                normal: Vec3::axis_y(),
            };
            let body = Body::fixed_to_world();
            draw.contact(body, body, &contact, Color::WHITE);
            renderer.end_frame();
            let bytes = renderer.take_bytes();
            let mut rest = bytes.as_slice();
            let commands: Vec<Command> = std::iter::from_fn(|| Command::read(&mut rest).unwrap()).collect();
            let Some(Command::EndFrame(frame)) = commands.last() else { panic!("one frame") };
            // The first line is of the marker of the first point
            let line = &frame.lines[0];
            ((line.to - line.from).length() / 2.0 * 10.0).round() as u32
        };
        assert_eq!(radius(1, [0.0; 3], 0.5), 1);
        assert_eq!(radius(1, [1.0, 0.0, 0.0], 0.5), 2);
        assert_eq!(radius(1, [0.0, 1.0, 0.0], 0.5), 2);
        assert_eq!(radius(1, [1.0, 0.0, 0.0], 0.0), 1);
        assert_eq!(radius(1, [0.0, 0.0, 1.0], 0.5), 1);
        assert_eq!(radius(2, [0.0, 0.0, 1.0], 0.5), 2);
    }
}
