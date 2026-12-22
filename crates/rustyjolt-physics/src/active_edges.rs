// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Active edges have no neighbour, or a large angle between the two faces. C++: the namespace `ActiveEdges`.

use rustyjolt_geometry::closest_point::get_bary_centric_coordinates_triangle;
use rustyjolt_math::Vec3;

/// Tests if an edge is active. Concave edges are not.
///
/// `normal1` is the normal of the triangle on the left side of the edge, seen from the top along `edge_direction`, and
/// `normal2` that of the other one. The edge is active when their angle is larger than the threshold.
pub fn is_edge_active(normal1: Vec3, normal2: Vec3, edge_direction: Vec3, cos_threshold_angle: f32) -> bool {
    // The triangles are back to back: more than 179 degrees
    let cos_angle_normals = normal1.dot(normal2);
    if cos_angle_normals < -0.999848 {
        return true;
    }

    // Concave edge
    if normal1.cross(normal2).dot(edge_direction) < 0.0 {
        return false;
    }

    cos_angle_normals < cos_threshold_angle
}

/// Returns `normal`, or `triangle_normal` when `point` is on an inactive edge of the triangle or in its interior.
///
/// The bits of `active_edges` are the edges v0-v1, v1-v2 and v2-v0; at least one must be 0. The normals can have any
/// length. `movement_direction` can be zero: `normal` is also used when it impedes this movement less.
pub fn fix_normal(
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    triangle_normal: Vec3,
    active_edges: u8,
    point: Vec3,
    normal: Vec3,
    movement_direction: Vec3,
) -> Vec3 {
    debug_assert!(active_edges != 0b111, "all edges are active, so the normal is correct");

    // It is hard to see the difference between sliding over a flat grid of triangles and hitting an edge, where the
    // triangle normal is right, and grazing a vertical triangle with an inactive edge, where the triangle normal would
    // make the object bounce back. So take the normal that changes the movement less.
    let normal_length = normal.length();
    let triangle_normal_length = triangle_normal.length();
    if movement_direction.dot(normal) * triangle_normal_length < movement_direction.dot(triangle_normal) * normal_length
    {
        return normal;
    }

    if active_edges == 0 {
        return triangle_normal;
    }

    // The normals are parallel, less than 1 degree apart: no need to look at the edges
    if triangle_normal.dot(normal) > 0.999848 * normal_length * triangle_normal_length {
        return normal;
    }

    const EPSILON: f32 = 1.0e-4;
    const ONE_MINUS_EPSILON: f32 = 1.0 - EPSILON;

    // The edges at the contact point; one of them must be active
    let (_, u, v, w) = get_bary_centric_coordinates_triangle(v0 - point, v1 - point, v2 - point);
    let colliding_edge = if u > ONE_MINUS_EPSILON {
        0b101
    } else if v > ONE_MINUS_EPSILON {
        0b011
    } else if w > ONE_MINUS_EPSILON {
        0b110
    } else if u < EPSILON {
        0b010
    } else if v < EPSILON {
        0b100
    } else if w < EPSILON {
        0b001
    } else {
        0 // In the interior
    };
    if active_edges & colliding_edge != 0 { normal } else { triangle_normal }
}
