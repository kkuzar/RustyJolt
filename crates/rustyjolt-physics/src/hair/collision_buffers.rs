// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The buffers with the hulls. C++: "Create Collision Shapes" in `Hair::Update`

use crate::hair::HairCollisionShape;
use crate::hair::context::LeafShape;
use crate::hair::hair::{upload, upload_words};
use crate::scale_helpers::is_inside_out;
use rustyjolt_compute::hlsl::{Float3, Float4};
use rustyjolt_compute::{ComputeBuffer, ComputeError, ComputeSystem};
use rustyjolt_geometry::Plane;
use rustyjolt_math::{Vec3, Vec4};
use std::sync::Arc;

/// The hulls near the hair. The buffers only grow. `None` before the first hull.
#[derive(Default)]
pub(super) struct CollisionBuffers {
    pub shapes: Option<Arc<dyn ComputeBuffer>>,
    pub planes: Option<Arc<dyn ComputeBuffer>>,
    pub vertices: Option<Arc<dyn ComputeBuffer>>,
    /// For each hull the number of faces, and for each face the start and the end of its vertices in this buffer. Then a 0,
    /// and then the vertices of all faces.
    pub indices: Option<Arc<dyn ComputeBuffer>>,
    /// The points of all hulls in the space of the hair.
    points: Vec<Vec3>,
}

impl CollisionBuffers {
    pub fn update(
        &mut self,
        shapes: &[LeafShape],
        system: &dyn ComputeSystem,
        words: &mut Vec<u32>,
    ) -> Result<(), ComputeError> {
        upload(
            &mut self.shapes,
            system,
            words,
            shapes.iter().map(|shape| HairCollisionShape {
                center_of_mass: shape.transform.get_translation().into(),
                linear_velocity: shape.linear_velocity.into(),
                angular_velocity: shape.angular_velocity.into(),
            }),
        )?;

        self.points.clear();
        for shape in shapes {
            let (hull, transform) = (shape.hull(), shape.transform.pre_scaled(shape.scale));
            self.points.extend((0..hull.get_num_points()).map(|i| transform * hull.get_point(i)));
        }
        let points = &self.points;
        upload(&mut self.vertices, system, words, points.iter().map(|&point| Float3::from(point)))?;

        // The faces, with the index of the first point of their hull
        let faces = || {
            let mut next_point = 0;
            shapes.iter().flat_map(move |shape| {
                let (hull, first_point) = (shape.hull(), next_point);
                next_point += hull.get_num_points();
                let inside_out = is_inside_out(shape.scale);
                (0..hull.get_num_faces()).map(move |face| (hull.get_face_vertices(face), first_point, inside_out))
            })
        };

        // From the transformed points, not from the planes of the hull
        upload(
            &mut self.planes,
            system,
            words,
            faces().map(|(face, first_point, inside_out)| {
                let [a, b, c] = [0, 1, 2].map(|i| points[first_point + usize::from(face[i])]);
                let plane = if inside_out { Plane::from_points_ccw(c, b, a) } else { Plane::from_points_ccw(a, b, c) };
                Float4::from(Vec4::from_vec3(plane.get_normal(), plane.get_constant()))
            }),
        )?;

        words.clear();
        let mut start = shapes.iter().map(|shape| 1 + 2 * shape.hull().get_num_faces()).sum::<usize>() + 1;
        for hull in shapes.iter().map(LeafShape::hull) {
            words.push(hull.get_num_faces() as u32);
            for face in 0..hull.get_num_faces() {
                let end = start + hull.get_num_vertices_in_face(face);
                words.extend([start as u32, end as u32]);
                start = end;
            }
        }
        words.push(0); // Terminator
        for (face, first_point, inside_out) in faces() {
            let index = |&i: &u8| first_point as u32 + u32::from(i);
            if inside_out {
                words.extend(face.iter().rev().map(index)); // Reverse winding order
            } else {
                words.extend(face.iter().map(index));
            }
        }
        debug_assert_eq!(words.len(), start);
        upload_words(&mut self.indices, system, words, 1)
    }
}
