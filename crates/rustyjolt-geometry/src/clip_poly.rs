// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::AABox;
use rustyjolt_core::StaticArray;
use rustyjolt_math::{Vec3, square};
use std::mem::swap;

/// Keeps the part of the polygon in front of a plane. The normal can have any length. The output must be empty.
///
/// Each time the polygon goes through the plane adds a point. For a convex polygon that is at most 1 point more, but
/// rounding errors can add more. All functions here panic when the output or a polygon in between becomes full.
pub fn clip_poly_vs_plane<const N: usize>(
    polygon_to_clip: &[Vec3],
    plane_origin: Vec3,
    plane_normal: Vec3,
    clipped_polygon: &mut StaticArray<Vec3, N>,
) {
    debug_assert!(polygon_to_clip.len() >= 2);
    debug_assert!(clipped_polygon.is_empty());

    // The state of the last point
    let mut e1 = polygon_to_clip[polygon_to_clip.len() - 1];
    let mut prev_num = (plane_origin - e1).dot(plane_normal);
    let mut prev_inside = prev_num < 0.0;

    for &e2 in polygon_to_clip {
        let num = (plane_origin - e2).dot(plane_normal);
        let mut cur_inside = num < 0.0;

        // The edge goes through the plane: add the point on the plane
        if cur_inside != prev_inside {
            // Solve (x - plane_origin) . plane_normal = 0 and x = e1 + t * (e2 - e1) for x
            let e12 = e2 - e1;
            let denom = e12.dot(plane_normal);
            if denom != 0.0 {
                clipped_polygon.push(e1 + (prev_num / denom) * e12);
            } else {
                // The edge is parallel to the plane: the point is on the same side as the last one
                cur_inside = prev_inside;
            }
        }

        if cur_inside {
            clipped_polygon.push(e2);
        }

        prev_num = num;
        prev_inside = cur_inside;
        e1 = e2;
    }
}

/// Clips against planes, each an origin and a normal. The output is empty when less than 3 points are left.
#[inline]
fn clip_poly_vs_planes<const N: usize>(
    polygon_to_clip: &[Vec3],
    planes: impl Iterator<Item = (Vec3, Vec3)>,
    clipped_polygon: &mut StaticArray<Vec3, N>,
) {
    clipped_polygon.clear();
    let (mut a, mut b) = (StaticArray::<Vec3, N>::default(), StaticArray::<Vec3, N>::default());
    let (mut source, mut target) = (&mut a, &mut b);
    for (i, (origin, normal)) in planes.enumerate() {
        target.clear();
        clip_poly_vs_plane(if i == 0 { polygon_to_clip } else { &source[..] }, origin, normal, target);
        if target.len() < 3 {
            return;
        }
        swap(&mut source, &mut target);
    }
    source.iter().for_each(|&v| clipped_polygon.push(v));
}

/// Clips a polygon against another one. Both are counterclockwise.
///
/// The edges of the clipping polygon, moved along `projection_direction`, are the clipping planes. The clipping polygon
/// must be counterclockwise when `projection_direction` points to the viewer. The direction can have any length.
///
/// Make `N` larger than the sum of the numbers of vertices: rounding errors can give more points than that. Two polygons
/// with 16 vertices gave up to 35.
pub fn clip_poly_vs_poly<const N: usize>(
    polygon_to_clip: &[Vec3],
    clipping_polygon: &[Vec3],
    projection_direction: Vec3,
    clipped_polygon: &mut StaticArray<Vec3, N>,
) {
    debug_assert!(clipping_polygon.len() >= 3);
    let planes = clipping_polygon.iter().enumerate().map(|(i, &clip_e1)| {
        let clip_e2 = clipping_polygon[(i + 1) % clipping_polygon.len()];
        // This normal points into the clipping polygon
        (clip_e1, projection_direction.cross(clip_e2 - clip_e1))
    });
    clip_poly_vs_planes(polygon_to_clip, planes, clipped_polygon);
}

/// Projects an edge along `projection_direction` onto a convex polygon, and returns the end points of the part that is
/// inside the polygon.
///
/// The output must be empty. It stays empty when the projected edge is almost a point, when the polygon is almost
/// parallel to the direction, or when the projected edge does not overlap the polygon. The direction can have any length.
pub fn clip_poly_vs_edge<const N: usize>(
    polygon_to_clip: &[Vec3],
    edge_vertex1: Vec3,
    edge_vertex2: Vec3,
    projection_direction: Vec3,
    clipped_polygon: &mut StaticArray<Vec3, N>,
) {
    debug_assert!(polygon_to_clip.len() >= 3);
    debug_assert!(clipped_polygon.is_empty());

    // This also stops when the first 3 vertices are on one line
    let polygon_normal = (polygon_to_clip[2] - polygon_to_clip[0]).cross(polygon_to_clip[1] - polygon_to_clip[0]);
    let direction_dot_normal = projection_direction.dot(polygon_normal);
    const MIN_POLYGON_NORMAL_COS_SQ: f32 = 1.0e-6;
    if square(direction_dot_normal)
        <= MIN_POLYGON_NORMAL_COS_SQ * projection_direction.length_sq() * polygon_normal.length_sq()
    {
        return;
    }

    // Project the edge onto the plane of the polygon
    let direction_div_dot = projection_direction / direction_dot_normal;
    let v1 = edge_vertex1 + polygon_normal.dot(polygon_to_clip[0] - edge_vertex1) * direction_div_dot;
    let v2 = edge_vertex2 + polygon_normal.dot(polygon_to_clip[0] - edge_vertex2) * direction_div_dot;
    let v12 = v2 - v1;
    let v12_len_sq = v12.length_sq();
    if v12_len_sq < 1.0e-12 {
        return;
    }

    // The normal of the plane that cuts the polygon along the edge
    let edge_normal = polygon_normal.cross(v12);

    // The state of the last point
    let mut e1 = polygon_to_clip[polygon_to_clip.len() - 1];
    let mut prev_num = (v1 - e1).dot(edge_normal);
    let mut prev_inside = prev_num < 0.0;

    // Bit 0: there is a point that is not v2, bit 1: there is a point that is not v1
    let mut clip_bits = 0;
    for &e2 in polygon_to_clip {
        let num = (v1 - e2).dot(edge_normal);
        let mut cur_inside = num < 0.0;

        // The polygon goes through the plane: add the point on the plane, but not outside the edge
        if cur_inside != prev_inside {
            // Solve (v1 - x) . edge_normal = 0 and x = e1 + t * (e2 - e1) for x
            let e12 = e2 - e1;
            let denom = e12.dot(edge_normal);
            if denom != 0.0 {
                let clipped_point = e1 + (prev_num / denom) * e12;
                let projection = (clipped_point - v1).dot(v12);
                let (point, bits) = if projection <= 0.0 {
                    (v1, 0b01)
                } else if projection >= v12_len_sq {
                    (v2, 0b10)
                } else {
                    (clipped_point, 0b11)
                };
                clipped_polygon.push(point);
                clip_bits |= bits;
            } else {
                // The edge is parallel to the plane: the point is on the same side as the last one
                cur_inside = prev_inside;
            }
        }

        prev_num = num;
        prev_inside = cur_inside;
        e1 = e2;
    }

    // All points are at the same end of the edge, so it does not overlap the polygon
    if clip_bits != 0b11 {
        clipped_polygon.clear();
    }
}

/// Keeps the part of a counterclockwise polygon that is inside the box.
pub fn clip_poly_vs_aabox<const N: usize>(
    polygon_to_clip: &[Vec3],
    aabox: &AABox,
    clipped_polygon: &mut StaticArray<Vec3, N>,
) {
    let planes = (0..6).map(|i| {
        let coord = i / 2;
        let (side, direction) = if i % 2 == 0 { (aabox.min, 1.0) } else { (aabox.max, -1.0) };
        let (mut origin, mut normal) = (Vec3::zero(), Vec3::zero());
        origin.set_component(coord, side[coord]);
        normal.set_component(coord, direction);
        (origin, normal)
    });
    clip_poly_vs_planes(polygon_to_clip, planes, clipped_polygon);
}
