// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::Face;
use rustyjolt_core::StaticArray;
use rustyjolt_geometry::{clip_poly_vs_edge, clip_poly_vs_plane};
use rustyjolt_math::{Vec3, square, std_max};
use std::cell::RefCell;
use std::mem::swap;

/// The contact points on one of two shapes.
pub type ContactPoints = StaticArray<Vec3, 64>;

/// The arrays that C++ has on the stack. To fill them with zeros takes longer than the rest of these functions, so each
/// thread keeps them.
#[derive(Default)]
struct Memory {
    /// C++ has 32 points and writes outside the array when there are more.
    clipped_faces: [StaticArray<Vec3, 144>; 2],
    projected: StaticArray<Vec3, 64>,
    penetration_depth_sq: StaticArray<f32, 64>,
}

thread_local! {
    static MEMORY: RefCell<Memory> = RefCell::default();
}

/// Clips face 2 against the edges of face 1 along `axis`. The result is empty when there are too many points: more than
/// 96 at any moment, which is only possible when the faces are not convex.
fn clip_face<'a>(
    face1: &[Vec3],
    face2: &[Vec3],
    axis: Vec3,
    arrays: &'a mut [StaticArray<Vec3, 144>; 2],
) -> &'a [Vec3] {
    // As `clip_poly_vs_poly`, which panics when there are too many points
    let [mut source, mut target] = arrays.each_mut();
    for (i, &e1) in face1.iter().enumerate() {
        let e2 = face1[if i + 1 < face1.len() { i + 1 } else { 0 }];
        target.clear();
        clip_poly_vs_plane(if i == 0 { face2 } else { source }, e1, axis.cross(e2 - e1), target);
        // A plane adds at most one point for each two points, so the next one cannot fill the array
        if !(3..=96).contains(&target.len()) {
            return &[];
        }
        swap(&mut source, &mut target);
    }
    source
}

/// Adds a contact point if there is a place for it.
fn add_contact_point(p1: Vec3, p2: Vec3, points_on1: &mut ContactPoints, points_on2: &mut ContactPoints) {
    if points_on1.len() < 64 {
        points_on1.push(p1);
        points_on2.push(p2);
    }
}

/// Keeps at most 4 of more than 4 contact points: more are not needed for a stable simulation.
///
/// `penetration_axis` is normalized. The points are relative to the center of mass of body 1.
pub fn prune_contact_points(penetration_axis: Vec3, points_on1: &mut ContactPoints, points_on2: &mut ContactPoints) {
    prune_contact_points_drawn(
        penetration_axis,
        points_on1,
        points_on2,
        #[cfg(feature = "debug-renderer")]
        None,
    );
}

/// [`prune_contact_points`] that draws what it does, at the center of mass of body 1.
pub(crate) fn prune_contact_points_drawn(
    penetration_axis: Vec3,
    points_on1: &mut ContactPoints,
    points_on2: &mut ContactPoints,
    #[cfg(feature = "debug-renderer")] draw: Option<(&crate::draw::StepDraw, rustyjolt_math::RVec3)>,
) {
    debug_assert!(points_on1.len() > 4);
    debug_assert!(points_on1.len() == points_on2.len());
    debug_assert!(penetration_axis.is_normalized(1.0e-6));

    // The points to keep have the largest (distance to center of mass) * (penetration depth). Neither may become zero.
    const MIN_DISTANCE_SQ: f32 = 1.0e-6; // 1 mm

    let keep = MEMORY.with_borrow_mut(|Memory { projected, penetration_depth_sq, .. }| {
        // The points on the plane through the center of mass, with the penetration axis as normal
        projected.clear();
        penetration_depth_sq.clear();
        for (&v1, &v2) in points_on1.iter().zip(points_on2.iter()) {
            projected.push(v1 - v1.dot(penetration_axis) * penetration_axis);
            penetration_depth_sq.push(std_max(MIN_DISTANCE_SQ, (v2 - v1).length_sq()));
        }

        // The point that is furthest from the center of mass has the biggest influence
        let mut point1 = 0;
        let mut value = std_max(MIN_DISTANCE_SQ, projected[0].length_sq()) * penetration_depth_sq[0];
        for (i, (p, depth_sq)) in projected.iter().zip(penetration_depth_sq.iter()).enumerate() {
            let v = std_max(MIN_DISTANCE_SQ, p.length_sq()) * depth_sq;
            if v > value {
                value = v;
                point1 = i;
            }
        }
        let point1v = projected[point1];

        // The point that is furthest from the first one. There always is one, because no value is NaN.
        let mut point2 = point1;
        value = -f32::MAX;
        for (i, (&p, depth_sq)) in projected.iter().zip(penetration_depth_sq.iter()).enumerate() {
            if i != point1 {
                let v = std_max(MIN_DISTANCE_SQ, (p - point1v).length_sq()) * depth_sq;
                if v > value {
                    value = v;
                    point2 = i;
                }
            }
        }
        let point2v = projected[point2];

        // The furthest points on both sides of the line through these two, for the largest area
        let (mut point3, mut point4) = (None, None);
        let (mut min_value, mut max_value) = (0.0, 0.0);
        let perp = (point2v - point1v).cross(penetration_axis);
        for (i, &p) in projected.iter().enumerate() {
            if i != point1 && i != point2 {
                let v = perp.dot(p - point1v);
                if v < min_value {
                    min_value = v;
                    point3 = Some(i);
                } else if v > max_value {
                    max_value = v;
                    point4 = Some(i);
                }
            }
        }

        // In this order they form a polygon
        [Some(point1), point3, Some(point2), point4]
    });
    #[cfg(feature = "debug-renderer")]
    if let Some((draw, center_of_mass)) = draw {
        draw.contact_point_reduction(center_of_mass, points_on1, keep);
    }
    for points in [points_on1, points_on2] {
        let kept = keep.map(|i| i.map(|i| points[i]));
        points.clear();
        kept.into_iter().flatten().for_each(|p| points.push(p));
    }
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
    manifold_between_two_faces_drawn(
        contact_point1,
        contact_point2,
        penetration_axis,
        max_contact_distance,
        shape1_face,
        shape2_face,
        points_on1,
        points_on2,
        #[cfg(feature = "debug-renderer")]
        None,
    );
}

/// [`manifold_between_two_faces`] that draws what it does, at the center of mass of body 1.
#[allow(clippy::too_many_arguments, reason = "as the function of C++")]
pub(crate) fn manifold_between_two_faces_drawn(
    contact_point1: Vec3,
    contact_point2: Vec3,
    penetration_axis: Vec3,
    max_contact_distance: f32,
    shape1_face: &Face,
    shape2_face: &Face,
    points_on1: &mut ContactPoints,
    points_on2: &mut ContactPoints,
    #[cfg(feature = "debug-renderer")] draw: Option<(&crate::draw::StepDraw, rustyjolt_math::RVec3)>,
) {
    debug_assert!(max_contact_distance > 0.0);
    #[cfg(feature = "debug-renderer")]
    if let Some((draw, center_of_mass)) = draw {
        draw.contact_point(center_of_mass, contact_point1, contact_point2, penetration_axis);
    }

    let (shape1_face, shape2_face): (&[Vec3], &[Vec3]) = (shape1_face, shape2_face);
    let old_size = points_on1.len();

    // With fewer points there is at most 1 contact point, or 2 when two edges match exactly, which is not stable anyway
    if shape1_face.len().min(shape2_face.len()) >= 2 && shape1_face.len().max(shape2_face.len()) >= 3 {
        // Exchange the shapes if face 2 has not enough points
        let swapped = shape2_face.len() < 3;
        let (face1, face2, axis) = if swapped {
            (shape2_face, shape1_face, -penetration_axis)
        } else {
            (shape1_face, shape2_face, penetration_axis)
        };

        let plane_origin = face1[0];
        let first_edge = face1[1] - plane_origin;

        MEMORY.with_borrow_mut(|Memory { clipped_faces, .. }| {
            let (clipped_face, plane_normal) = if face1.len() >= 3 {
                (clip_face(face1, face2, axis, clipped_faces), first_edge.cross(face1[2] - plane_origin))
            } else {
                let clipped_face = &mut clipped_faces[0];
                clipped_face.clear();
                clip_poly_vs_edge(face2, face1[0], face1[1], axis, clipped_face);
                // Perpendicular to the edge, in the plane of the edge and the penetration axis
                (&clipped_face[..], first_edge.cross(axis).cross(first_edge))
            };

            // If the axis and the normal are almost perpendicular, use the contact points instead
            const MIN_COS_SQ: f32 = 1.0e-6;
            let axis_len_sq = axis.length_sq();
            let axis_dot_normal = axis.dot(plane_normal);
            if square(axis_dot_normal) > MIN_COS_SQ * axis_len_sq * plane_normal.length_sq() {
                let axis_len = axis_len_sq.sqrt();
                for &p2 in clipped_face {
                    // Move the point along the axis to the plane of face 1, by solving for p1:
                    // p1 = p2 - distance * axis
                    // (p1 - plane_origin) . plane_normal = 0
                    let distance = (p2 - plane_origin).dot(plane_normal) / axis_dot_normal;
                    if distance * axis_len < max_contact_distance {
                        let p1 = p2 - distance * axis;
                        let (p1, p2) = if swapped { (p2, p1) } else { (p1, p2) };
                        add_contact_point(p1, p2, points_on1, points_on2);
                    }
                }
            }

            #[cfg(feature = "debug-renderer")]
            if let Some((draw, center_of_mass)) = draw {
                let new_points = (&points_on1[old_size..], &points_on2[old_size..]);
                let faces = [shape1_face, shape2_face];
                draw.supporting_faces(center_of_mass, clipped_face, faces, (plane_origin, plane_normal), new_points);
            }
        });
    }

    // Nothing is left: use the contact point itself
    if points_on1.len() == old_size {
        add_contact_point(contact_point1, contact_point2, points_on1, points_on2);
    }
}
