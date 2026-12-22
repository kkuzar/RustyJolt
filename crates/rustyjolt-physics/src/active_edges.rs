// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file

//! Active edges have no neighbour, or a large angle between the two faces. C++: the namespace `ActiveEdges`.

use rustyjolt_math::Vec3;

/// Tests if an edge is active. Concave edges are not.
///
/// `normal1` is the normal of the triangle on the left side of the edge, seen from the top along `edge_direction`, and
/// `normal2` that of the other one. The edge is active when their angle is larger than the threshold.
pub fn is_edge_active(normal1: Vec3, normal2: Vec3, edge_direction: Vec3, cos_threshold_angle: f32) -> bool {
    todo!()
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
    todo!()
}
