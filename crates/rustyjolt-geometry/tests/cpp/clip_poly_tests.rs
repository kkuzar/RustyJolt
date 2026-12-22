// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::StaticArray;
use rustyjolt_geometry::clip_poly_vs_edge;
use rustyjolt_math::{Vec3, square};

type Polygon = StaticArray<Vec3, 32>;

/// Square of 2 x 2 in the XZ plane at Y = 0
fn get_square() -> Polygon {
    [Vec3::new(-1.0, 0.0, -1.0), Vec3::new(1.0, 0.0, -1.0), Vec3::new(1.0, 0.0, 1.0), Vec3::new(-1.0, 0.0, 1.0)]
        .into_iter()
        .collect()
}

/// Checks that the clipped result consists of 2 points: point1 and point2 (in any order)
fn check_points(clipped: &Polygon, point1: Vec3, point2: Vec3) {
    assert_eq!(clipped.len(), 2);
    let close = |a: Vec3, b: Vec3| a.is_close(b, 1.0e-12);
    assert!(
        (close(clipped[0], point1) && close(clipped[1], point2))
            || (close(clipped[0], point2) && close(clipped[1], point1))
    );
}

// CPP: ClipPolyTests::TestClipPolyVsEdge
#[test]
fn test_clip_poly_vs_edge() {
    // Horizontal edge above the square, projected along -Y. The square is cut along the X axis and the result is clamped to the edge.
    let mut clipped = Polygon::default();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(-0.5, 0.5, 0.0),
        Vec3::new(0.5, 0.5, 0.0),
        Vec3::new(0.0, -2.0, 0.0),
        &mut clipped,
    );
    check_points(&clipped, Vec3::new(-0.5, 0.0, 0.0), Vec3::new(0.5, 0.0, 0.0));
}

// CPP: ClipPolyTests::TestClipPolyVsEdgeStickOutMinusX
#[test]
fn test_clip_poly_vs_edge_stick_out_minus_x() {
    // Horizontal edge above the square, sticking out in -X, projected along -Y. The square is cut along the X axis and the result is clamped to the edge.
    let mut clipped = Polygon::default();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(-1.5, 0.5, 0.0),
        Vec3::new(0.5, 0.5, 0.0),
        Vec3::new(0.0, -2.0, 0.0),
        &mut clipped,
    );
    check_points(&clipped, Vec3::new(-1.0, 0.0, 0.0), Vec3::new(0.5, 0.0, 0.0));
}

// CPP: ClipPolyTests::TestClipPolyVsEdgeStickOutPlusX
#[test]
fn test_clip_poly_vs_edge_stick_out_plus_x() {
    // Horizontal edge above the square, sticking out in +X, projected along -Y. The square is cut along the X axis and the result is clamped to the edge.
    let mut clipped = Polygon::default();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(-0.5, 0.5, 0.0),
        Vec3::new(1.5, 0.5, 0.0),
        Vec3::new(0.0, -2.0, 0.0),
        &mut clipped,
    );
    check_points(&clipped, Vec3::new(-0.5, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
}

// CPP: ClipPolyTests::TestClipPolyVsEdgeStickOutBothSides
#[test]
fn test_clip_poly_vs_edge_stick_out_both_sides() {
    // Horizontal edge above the square, sticking out on both sides, projected along -Y. The result is the cut through the square, no clamping takes place.
    let mut clipped = Polygon::default();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(-1.5, 0.5, 0.0),
        Vec3::new(1.5, 0.5, 0.0),
        Vec3::new(0.0, -2.0, 0.0),
        &mut clipped,
    );
    check_points(&clipped, Vec3::new(-1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
}

// CPP: ClipPolyTests::TestClipPolyVsEdgeNotOverlapping
#[test]
fn test_clip_poly_vs_edge_not_overlapping() {
    // Horizontal edge not overlapping the square, projected along -Y. The square is cut along the X axis, but the cut doesn't overlap with the edge.
    let mut clipped = Polygon::default();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(-2.5, 0.5, 0.0),
        Vec3::new(-1.5, 0.5, 0.0),
        Vec3::new(0.0, -2.0, 0.0),
        &mut clipped,
    );
    assert!(clipped.is_empty());

    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(2.5, 0.5, 0.0),
        Vec3::new(1.5, 0.5, 0.0),
        Vec3::new(0.0, -2.0, 0.0),
        &mut clipped,
    );
    assert!(clipped.is_empty());
}

// CPP: ClipPolyTests::TestClipPolyVsEdgeMissingPolygon
#[test]
fn test_clip_poly_vs_edge_missing_polygon() {
    // Horizontal edge next to the square, projected along -Y. The plane through the edge and the projection direction doesn't intersect the square.
    let mut clipped = Polygon::default();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(-0.5, 0.5, 2.0),
        Vec3::new(0.5, 0.5, 2.0),
        Vec3::new(0.0, -2.0, 0.0),
        &mut clipped,
    );
    assert!(clipped.is_empty());
}

// CPP: ClipPolyTests::TestClipPolyVsEdgeTouching
#[test]
fn test_clip_poly_vs_edge_touching() {
    // Horizontal edge that touches the square from the outside, projected along -Y. This should return no point (this decision was made because otherwise it would return a line segment of 2 coinciding points)
    let mut clipped = Polygon::default();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(-2.0, 0.5, 0.0),
        Vec3::new(-1.0, 0.5, 0.0),
        Vec3::new(0.0, -2.0, 0.0),
        &mut clipped,
    );
    assert!(clipped.is_empty());

    clipped.clear();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(2.0, 0.5, 0.0),
        Vec3::new(1.0, 0.5, 0.0),
        Vec3::new(0.0, -2.0, 0.0),
        &mut clipped,
    );
    assert!(clipped.is_empty());

    // Horizontal edge inside the square that ends exactly on its boundary
    clipped.clear();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(-1.0, 0.5, 0.0),
        Vec3::new(0.0, 0.5, 0.0),
        Vec3::new(0.0, -2.0, 0.0),
        &mut clipped,
    );
    check_points(&clipped, Vec3::new(-1.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 0.0));
}

// CPP: ClipPolyTests::TestClipPolyVsEdgeObliqueProjection
#[test]
fn test_clip_poly_vs_edge_oblique_projection() {
    // Horizontal edge above the square, projected along a direction that is not parallel to the polygon normal.
    // Projecting the edge along the projection direction moves it by 0.25 in X.
    let mut clipped = Polygon::default();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(-0.5, 0.5, 0.0),
        Vec3::new(0.5, 0.5, 0.0),
        Vec3::new(1.0, -2.0, 0.0),
        &mut clipped,
    );
    check_points(&clipped, Vec3::new(-0.25, 0.0, 0.0), Vec3::new(0.75, 0.0, 0.0));

    // Same, but now the projected edge sticks out of the square in +X
    clipped.clear();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(0.0, 0.5, 0.0),
        Vec3::new(1.5, 0.5, 0.0),
        Vec3::new(1.0, -2.0, 0.0),
        &mut clipped,
    );
    check_points(&clipped, Vec3::new(0.25, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
}

// CPP: ClipPolyTests::TestClipPolyVsEdgeObliqueProjectionSideways
#[test]
fn test_clip_poly_vs_edge_oblique_projection_sideways() {
    // Horizontal edge above the square, projected along a direction that is tilted perpendicular to the edge.
    // The edge, the projection direction and the polygon normal are not coplanar, projecting the edge along the projection direction moves it by 0.25 in Z.
    let mut clipped = Polygon::default();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(-0.5, 0.5, 0.0),
        Vec3::new(0.5, 0.5, 0.0),
        Vec3::new(0.0, -2.0, 1.0),
        &mut clipped,
    );
    check_points(&clipped, Vec3::new(-0.5, 0.0, 0.25), Vec3::new(0.5, 0.0, 0.25));

    // Same, but now the projected edge sticks out of the square in +X so that one of the points is not clamped to the edge
    clipped.clear();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(0.0, 0.5, 0.0),
        Vec3::new(1.5, 0.5, 0.0),
        Vec3::new(0.0, -2.0, 1.0),
        &mut clipped,
    );
    check_points(&clipped, Vec3::new(0.0, 0.0, 0.25), Vec3::new(1.0, 0.0, 0.25));
}

// CPP: ClipPolyTests::TestClipPolyVsEdgeParallelToProjectionDirection
#[test]
fn test_clip_poly_vs_edge_parallel_to_projection_direction() {
    // Edge that is (nearly) parallel to the projection direction projects onto a single point, the clipping plane is not defined in this case.
    let mut clipped = Polygon::default();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(1.0e-7, 0.5, -1.0e-7),
        Vec3::new(1.0e-7, 1.0, -1.0e-7),
        Vec3::new(2.0e-11, -2.0, -2.0e-11),
        &mut clipped,
    );
    assert!(clipped.is_empty());

    // Exactly parallel
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(0.0, 0.5, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, -2.0, 0.0),
        &mut clipped,
    );
    assert!(clipped.is_empty());
}

// CPP: ClipPolyTests::TestClipPolyVsEdgeParallelToProjectionDirectionTiltedPolygon
#[test]
fn test_clip_poly_vs_edge_parallel_to_projection_direction_tilted_polygon() {
    // Edge that is nearly parallel to the projection direction and that pierces the polygon, but this time the polygon is tilted with respect to the projection direction.
    // The projection of the edge along the projection direction is a tiny segment around (0.25, 0, 0), so all returned points should be close to that.
    // The plane through the edge and the projection direction is determined by the small deviation of the edge in Z, so it cuts the square along the Z axis at X = 0.25.
    let projection_direction = Vec3::new(1.0, -2.0, 0.0);
    let edge_vertex1 = Vec3::new(0.0, 0.5, 0.0);
    let edge_vertex2 = edge_vertex1 + 0.5 * projection_direction + Vec3::new(0.0, 0.0, 1.0e-5);
    let mut clipped = Polygon::default();
    clip_poly_vs_edge(&get_square(), edge_vertex1, edge_vertex2, projection_direction, &mut clipped);
    for v in clipped.iter() {
        assert!(v.is_close(Vec3::new(0.25, 0.0, 0.0), square(1.0e-3)));
    }
}

// CPP: ClipPolyTests::TestClipPolyVsEdgePerpendicularToPolygon
#[test]
fn test_clip_poly_vs_edge_perpendicular_to_polygon() {
    // Edge that is perpendicular to the polygon, but not parallel to the projection direction.
    // Projected along the projection direction, the edge runs from (0.25, 0, 0) to (0.5, 0, 0).
    let mut clipped = Polygon::default();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(0.0, 0.5, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(1.0, -2.0, 0.0),
        &mut clipped,
    );
    check_points(&clipped, Vec3::new(0.25, 0.0, 0.0), Vec3::new(0.5, 0.0, 0.0));
}

// CPP: ClipPolyTests::TestClipPolyVsEdgePolygonParallelToProjectionDirection
#[test]
fn test_clip_poly_vs_edge_polygon_parallel_to_projection_direction() {
    // The square is (nearly) parallel to the projection direction, so the edge cannot be projected onto it.
    // The edge pierces the square, so the plane through the edge and the projection direction does cut the square (along the X axis).
    let mut clipped = Polygon::default();
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(0.0, 0.5, 0.0),
        Vec3::new(0.0, -0.5, 0.0),
        Vec3::new(2.0, 2.0e-7, 0.0),
        &mut clipped,
    );
    assert!(clipped.is_empty());

    // Exactly parallel
    clip_poly_vs_edge(
        &get_square(),
        Vec3::new(0.0, 0.5, 0.0),
        Vec3::new(0.0, -0.5, 0.0),
        Vec3::new(2.0, 0.0, 0.0),
        &mut clipped,
    );
    assert!(clipped.is_empty());
}
