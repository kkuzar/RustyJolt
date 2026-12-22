// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::CollideSoftBodyVertex;
use crate::scale_helpers::is_inside_out;
use rustyjolt_geometry::Plane;
use rustyjolt_geometry::closest_point::get_closest_point_on_triangle;
use rustyjolt_math::{Mat44, Vec3};

/// The thickness of triangles, behind them. It must be smaller than the smallest wall, so that the back of a triangle does
/// not come out on the other side. When it is too small, vertices can go through. In C++ `sTriangleThickness`, which the
/// application can change.
const TRIANGLE_THICKNESS: f32 = 0.1;

/// Collides vertices of a soft body with triangles: for each vertex call [`Self::start_vertex`], then
/// [`Self::process_triangle`] for each triangle, then [`Self::finish_vertex`].
///
/// Triangles have a constant thickness of 0.1 behind them; C++ has `sTriangleThickness`, which the application can change.
///
/// The public fields are protected in C++: the code that walks through a mesh or a height field needs them to skip triangles.
pub struct CollideSoftBodyVerticesVsTriangles {
    /// The scale of the triangles.
    pub scale: Vec3,
    /// The vertex in the space of the triangles.
    pub local_position: Vec3,
    /// The squared distance to the closest triangle until now.
    pub closest_distance_sq: f32,
    transform: Mat44,
    inv_transform: Mat44,
    /// -1 if the triangles are inside out, 1 if not.
    normal_sign: f32,
    /// The closest triangle, the point on it relative to the vertex, and the set of the feature.
    triangle: [Vec3; 3],
    closest_point: Vec3,
    set: u32,
}

impl CollideSoftBodyVerticesVsTriangles {
    /// The transform, without scale, brings the triangles to the space of the vertices.
    pub fn new(center_of_mass_transform: Mat44, scale: Vec3) -> Self {
        Self {
            scale,
            local_position: Vec3::zero(),
            closest_distance_sq: f32::MAX,
            transform: center_of_mass_transform,
            inv_transform: center_of_mass_transform.inversed_rotation_translation(),
            normal_sign: if is_inside_out(scale) { -1.0 } else { 1.0 },
            triangle: [Vec3::zero(); 3],
            closest_point: Vec3::zero(),
            set: 0,
        }
    }

    /// Starts with a vertex.
    #[inline]
    pub fn start_vertex(&mut self, vertex: &CollideSoftBodyVertex) {
        self.local_position = self.inv_transform * vertex.position;
        self.closest_distance_sq = f32::MAX;
    }

    /// Keeps the triangle if it is the closest one.
    #[inline]
    pub fn process_triangle(&mut self, v0: Vec3, v1: Vec3, v2: Vec3) {
        // Apply the scale to the triangle
        let v0 = self.scale * v0;
        let v1 = self.scale * v1;
        let v2 = self.scale * v2;

        // Get the closest point from the vertex to the triangle
        let p = self.local_position;
        let (closest_point, set) = get_closest_point_on_triangle::<false>(v0 - p, v1 - p, v2 - p);
        let dist_sq = closest_point.length_sq();
        if dist_sq < self.closest_distance_sq {
            self.triangle = [v0, v1, v2];
            self.closest_point = closest_point;
            self.closest_distance_sq = dist_sq;
            self.set = set;
        }
    }

    /// Stores the collision with the closest triangle in the vertex.
    #[inline]
    pub fn finish_vertex(&self, vertex: &mut CollideSoftBodyVertex, colliding_shape_index: i32) {
        if self.closest_distance_sq >= f32::MAX {
            return;
        }

        // Convert triangle to world space
        let [v0, v1, v2] = self.triangle.map(|v| self.transform * v);
        let triangle_normal = self.normal_sign * (v1 - v0).cross(v2 - v0).normalized_or(Vec3::axis_y());

        if self.set == 0b111 {
            // Closest is interior to the triangle, use plane as collision plane but don't allow more than TRIANGLE_THICKNESS
            // penetration because otherwise a triangle half a level a way will have a huge penetration if it is back facing
            let penetration = triangle_normal.dot(v0 - vertex.position);
            if penetration < TRIANGLE_THICKNESS && vertex.update_penetration(penetration) {
                vertex.set_collision(Plane::from_point_and_normal(v0, triangle_normal), colliding_shape_index);
            }
        } else {
            // Closest point is on an edge or vertex, use closest point as collision plane
            let closest_point = self.transform * (self.local_position + self.closest_point);
            let normal = vertex.position - closest_point;
            // Ignore back facing edges
            if normal.dot(triangle_normal) > 0.0 {
                let normal_length = normal.length();
                if vertex.update_penetration(-normal_length) {
                    let normal = if normal_length > 0.0 { normal / normal_length } else { triangle_normal };
                    vertex.set_collision(Plane::from_point_and_normal(closest_point, normal), colliding_shape_index);
                }
            }
        }
    }
}
