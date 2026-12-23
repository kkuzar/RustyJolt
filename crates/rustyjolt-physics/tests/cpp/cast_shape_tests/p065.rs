// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{Mat44, Vec3};
use rustyjolt_physics::*;

fn cast(
    position: Vec3,
    direction: Vec3,
    back_faces: EBackFaceMode,
    deepest: bool,
    shape: &Shape,
) -> Vec<ShapeCastResult> {
    let sphere = SphereShapeSettings::new(0.2, None).create().unwrap();
    let mut collector = AllHitCollisionCollector::default();
    CollisionDispatch::cast_shape_vs_shape_local_space(
        &ShapeCast::new(&sphere, Vec3::one(), Mat44::translation(position), direction),
        &ShapeCastSettings {
            back_face_mode_triangles: back_faces,
            back_face_mode_convex: back_faces,
            return_deepest_point: deepest,
            ..Default::default()
        },
        shape,
        Vec3::one(),
        ShapeFilterArg::default(),
        &Mat44::identity(),
        SubShapeIDCreator::default(),
        SubShapeIDCreator::default(),
        &mut collector,
    );
    collector.hits
}

/// A sphere against a vertex or an edge.
fn test_cast_sphere_vertex_or_edge(position: Vec3, direction: Vec3, triangle: &Shape) {
    let hits = cast(position - direction, direction, EBackFaceMode::CollideWithBackFaces, false, triangle);
    let [hit] = &hits[..] else { panic!("{} hits", hits.len()) };
    assert_approx!(hit.fraction, 1.0 - 0.2 / direction.length(), 1.0e-4);
    assert_approx!(hit.base.penetration_axis.normalized(), direction.normalized(), 1.0e-3);
    assert_approx!(hit.base.penetration_depth, 0.0, 1.0e-3);
    assert_approx!(hit.base.contact_point_on1, position, 1.0e-3);
    assert_approx!(hit.base.contact_point_on2, position, 1.0e-3);
}

/// A sphere against a triangle around the origin with normal Z.
fn test_cast_sphere_triangle(triangle: &Shape) {
    use EBackFaceMode::{CollideWithBackFaces, IgnoreBackFaces};
    let z = Vec3::axis_z();
    let check = |hits: &[ShapeCastResult], fraction: f32, axis: Vec3, is_back_face: bool| {
        let [hit] = hits else { panic!("{} hits", hits.len()) };
        assert_approx!(hit.fraction, fraction, 1.0e-4);
        assert_approx!(hit.base.penetration_axis.normalized(), axis, 1.0e-3);
        assert_eq!(hit.base.penetration_depth, 0.0);
        assert_approx!(hit.base.contact_point_on1, Vec3::zero(), 1.0e-3);
        assert_approx!(hit.base.contact_point_on2, Vec3::zero(), 1.0e-3);
        assert_eq!(hit.is_back_face_hit, is_back_face);
    };

    // Hit front face
    let fraction = (15.0 - 0.2) / 30.0;
    check(&cast(15.0 * z, -30.0 * z, IgnoreBackFaces, false, triangle), fraction, -z, false);

    // Hit back face -> ignored
    assert!(cast(-15.0 * z, 30.0 * z, IgnoreBackFaces, false, triangle).is_empty());

    // Hit back face -> collision
    check(&cast(-15.0 * z, 30.0 * z, CollideWithBackFaces, false, triangle), fraction, z, true);

    // Hit back face while starting in collision -> ignored
    assert!(cast(-0.1 * z, 15.0 * z, IgnoreBackFaces, true, triangle).is_empty());

    // Hit back face while starting in collision -> collision
    let hits = cast(-0.1 * z, 15.0 * z, CollideWithBackFaces, true, triangle);
    let [hit] = &hits[..] else { panic!("{} hits", hits.len()) };
    assert_approx!(hit.fraction, 0.0);
    assert_approx!(hit.base.penetration_axis.normalized(), z, 1.0e-3);
    assert_approx!(hit.base.penetration_depth, 0.1, 1.0e-3);
    assert_approx!(hit.base.contact_point_on1, 0.1 * z, 1.0e-3);
    assert_approx!(hit.base.contact_point_on2, Vec3::zero(), 1.0e-3);
    assert!(hit.is_back_face_hit);

    // Hit vertex 1, 2 and 3, then edge 1, 2 and 3
    for [x, y, direction_x, direction_y] in [
        [50.0, 25.0, -10.0, -10.0],
        [-50.0, 25.0, 10.0, -10.0],
        [0.0, -25.0, 0.0, 10.0],
        [0.0, 25.0, 0.0, -10.0],
        [-25.0, 0.0, 10.0, 10.0],
        [25.0, 0.0, -10.0, 10.0],
    ] {
        test_cast_sphere_vertex_or_edge(Vec3::new(x, y, 0.0), Vec3::new(direction_x, direction_y, 0.0), triangle);
    }
}

// CPP: CastShapeTests::TestCastSphereTriangle
#[test]
fn cast_sphere_triangle() {
    let [v1, v2, v3] = [Vec3::new(50.0, 25.0, 0.0), Vec3::new(-50.0, 25.0, 0.0), Vec3::new(0.0, -25.0, 0.0)];

    // Create triangle
    test_cast_sphere_triangle(&TriangleShapeSettings::new(v1, v2, v3, 0.0, None).create().unwrap());

    // Create a triangle mesh shape
    let mesh = MeshShapeSettings::new(&[Triangle::new(v1, v2, v3, 0, 0)], Vec::new());
    test_cast_sphere_triangle(&mesh.create().unwrap());
}
