// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `ConvexHullShape::Draw` and `DrawShrunkShape`.

use super::ConvexHullShape;
use crate::shape::draw::cull_mode;
use crate::*;
use rustyjolt_debug::{CastShadow, DebugRenderer, Geometry, GeometryRef, Triangle};
use rustyjolt_math::{Color, Mat44, RMat44, Vec3};

impl ConvexHullShape {
    pub(in crate::shape) fn draw(
        &self,
        renderer: &dyn DebugRenderer,
        center_of_mass_transform: RMat44,
        scale: Vec3,
        settings: &ShapeDrawSettings,
        color: Color,
    ) {
        let geometry: GeometryRef = self.draw_cache.get(renderer, (), || {
            let mut triangles = Vec::new();
            for face in &self.faces {
                let vertices = self.vertices(*face);
                let position = |v: u8| self.points[usize::from(v)].position;
                // The first triangle of the polygon, then the others
                let (v0, v1, v2) = (position(vertices[0]), position(vertices[1]), position(vertices[2]));
                let uv_direction = (v1 - v0).normalized();
                let triangle = |v1, v2| Triangle::with_uv(v0, v1, v2, Color::WHITE, v0, uv_direction);
                triangles.push(triangle(v1, v2));
                triangles.extend(vertices[2..].windows(2).map(|w| triangle(position(w[0]), position(w[1]))));
            }
            let batch = renderer.create_triangle_batch(&triangles);
            GeometryRef::new(Geometry::with_batch(batch, self.local_bounds))
        });
        let transform = center_of_mass_transform.pre_scaled(scale);
        renderer.draw_geometry(transform, color, &geometry, cull_mode(scale), CastShadow::On, settings.draw_mode());

        if settings.switches.convex_hull_face_outlines {
            for face in &self.faces {
                let vertices = self.vertices(*face);
                let position = |v: u8| transform * self.points[usize::from(v)].position;
                renderer.draw_line(position(vertices[vertices.len() - 1]), position(vertices[0]), Color::GREY);
                for w in vertices.windows(2) {
                    renderer.draw_line(position(w[0]), position(w[1]), Color::GREY);
                }
            }
        }
    }

    /// Draws how far each corner moves when the hull shrinks by the convex radius, with the normals of the faces that
    /// set the place, and the numbers of the corners. C++: `DrawShrunkShape`.
    pub fn draw_shrunk_shape(&self, renderer: &dyn DebugRenderer, center_of_mass_transform: RMat44, scale: Vec3) {
        let mut buffer = SupportBuffer::default();
        let support = (self.convex_radius > 0.0)
            .then(|| self.get_support_function(ESupportMode::ExcludeConvexRadius, &mut buffer, scale))
            .flatten();
        let shrunk = match &support {
            Some(ConvexSupport::Points { points, .. }) => Some(&points[..]),
            _ => None,
        };
        let transform = center_of_mass_transform * Mat44::scale(scale);
        for (p, point) in self.points.iter().enumerate() {
            let position = transform * point.position;
            // As in C++ a scaled hull gets the scale twice here
            let shrunk_point = shrunk.map_or(position, |points| transform * points[p]);
            renderer.draw_line(position, shrunk_point, Color::GREEN);

            let first = point.first_face as usize;
            for &face in &self.face_idx[first..first + point.num_faces_for_shrinking as usize] {
                let end = position + 0.1 * self.planes[usize::from(face)].get_normal();
                renderer.draw_line(position, end, Color::YELLOW);
            }
            renderer.draw_text_3d(position, &p.to_string(), Color::WHITE, 0.1);
        }
    }
}
