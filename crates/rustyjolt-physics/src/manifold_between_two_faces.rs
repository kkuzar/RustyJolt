// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file

use crate::Face;
use rustyjolt_core::StaticArray;
use rustyjolt_math::Vec3;

/// The contact points on one of two shapes.
pub type ContactPoints = StaticArray<Vec3, 64>;

/// Keeps at most 4 of more than 4 contact points: more are not needed for a stable simulation.
///
/// `penetration_axis` is normalized. The points are relative to the center of mass of body 1.
pub fn prune_contact_points(penetration_axis: Vec3, points_on1: &mut ContactPoints, points_on2: &mut ContactPoints) {
    todo!()
}

/// Adds the contact points between two faces to `points_on1` and `points_on2`, or `contact_point1` and
/// `contact_point2` when there are none.
///
/// It clips face 2 against face 1. Points that are more than `max_contact_distance` in front of face 1 are left out.
pub fn manifold_between_two_faces(
    contact_point1: Vec3,
    contact_point2: Vec3,
    penetration_axis: Vec3,
    max_contact_distance: f32,
    shape1_face: &Face,
    shape2_face: &Face,
    points_on1: &mut ContactPoints,
    points_on2: &mut ContactPoints,
) {
    todo!()
}
