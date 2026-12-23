// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use rustyjolt_math::{Mat44, Vec3};
use rustyjolt_physics::*;

fn cast_sphere(
    radius: f32,
    start: Vec3,
    direction: Vec3,
    [v0, v1, v2]: [Vec3; 3],
    active_edges: u8,
) -> Vec<ShapeCastResult> {
    let sphere = Shape::from(SphereShape::new(radius, None).unwrap());
    let cast = ShapeCast::new(&sphere, Vec3::one(), Mat44::translation(start), direction);
    let (settings, mut collector) = (ShapeCastSettings::default(), AllHitCollisionCollector::default());
    let id = SubShapeIDCreator::default();
    let sphere = sphere.as_sphere().unwrap();
    CastSphereVsTriangles::new(sphere, &cast, &settings, Vec3::one(), Mat44::identity(), id, &mut collector).cast(
        v0,
        v1,
        v2,
        active_edges,
        SubShapeID::default(),
    );
    collector.hits
}

fn cast_box(start: Vec3, direction: Vec3, [v0, v1, v2]: [Vec3; 3], return_deepest_point: bool) -> Vec<ShapeCastResult> {
    let shape = BoxShape::new(Vec3::replicate(1.0), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    let cast = ShapeCast::new(&shape, Vec3::one(), Mat44::translation(start), direction);
    let settings = ShapeCastSettings { return_deepest_point, ..Default::default() };
    let (mut collector, mut buffer) = (AllHitCollisionCollector::default(), SupportBuffer::default());
    let id = SubShapeIDCreator::default();
    CastConvexVsTriangles::new(&cast, &settings, Vec3::one(), Mat44::identity(), id, &mut collector, &mut buffer).cast(
        v0,
        v1,
        v2,
        0,
        SubShapeID::default(),
    );
    collector.hits
}

/// This was a wrong hit in C++, see <https://github.com/jrouwe/JoltPhysics/issues/886>.
#[expect(clippy::excessive_precision, reason = "the numbers of C++")]
// CPP: CastShapeTests::TestCastSphereVsDegenerateTriangle
#[test]
fn cast_sphere_vs_degenerate_triangle() {
    let hits = cast_sphere(
        0.2,
        Vec3::new(14.8314590, 8.19055080, -4.30825043),
        Vec3::new(-0.0988006592, 5.96046448e-08, 0.000732421875),
        [
            Vec3::new(14.5536213, 10.5973721, -0.00600051880),
            Vec3::new(14.5536213, 10.5969315, -3.18638134),
            Vec3::new(14.5536213, 10.5969315, -5.18637228),
        ],
        0b111,
    );
    assert!(hits.is_empty());
}

/// A box against a degenerate triangle (a line).
// CPP: CastShapeTests::TestCastBoxVsLineTriangle
#[test]
fn cast_box_vs_line_triangle() {
    let hits = cast_box(
        Vec3::new(-2.0, 0.0, 0.0),
        Vec3::new(2.0, 0.0, 0.0),
        [Vec3::zero(), Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0)],
        false,
    );
    let hit = &hits[0];
    assert_approx!(hit.fraction, 0.5);
    assert_approx!(hit.base.contact_point_on1, Vec3::zero());
    assert_approx!(hit.base.contact_point_on2, Vec3::zero());
    assert_approx!(hit.base.penetration_depth, 0.0);
    assert_approx!(hit.base.penetration_axis.normalized(), Vec3::axis_x());
    assert!(!hit.is_back_face_hit);
}

/// A box against a degenerate triangle (a point).
// CPP: CastShapeTests::TestCastBoxVsPointTriangle
#[test]
fn cast_box_vs_point_triangle() {
    let hits = cast_box(Vec3::new(3.0, 0.0, 0.0), Vec3::new(-2.0, 0.0, 0.0), [Vec3::new(1.0, 0.0, 0.0); 3], false);
    let hit = &hits[0];
    assert_approx!(hit.fraction, 0.5);
    assert_approx!(hit.base.contact_point_on1, Vec3::new(1.0, 0.0, 0.0));
    assert_approx!(hit.base.contact_point_on2, Vec3::new(1.0, 0.0, 0.0));
    assert_approx!(hit.base.penetration_depth, 0.0);
    assert_approx!(hit.base.penetration_axis.normalized(), -Vec3::axis_x());
    assert!(!hit.is_back_face_hit);
}

/// A box without movement against a degenerate triangle (a point).
// CPP: CastShapeTests::TestDegenerateCastBoxVsPointTriangle
#[test]
fn degenerate_cast_box_vs_point_triangle() {
    let hits = cast_box(Vec3::new(1.5, 0.0, 0.0), Vec3::zero(), [Vec3::new(1.0, 0.0, 0.0); 3], true);
    let hit = &hits[0];
    assert_eq!(hit.fraction, 0.0);
    assert_approx!(hit.base.contact_point_on1, Vec3::new(0.5, 0.0, 0.0));
    assert_approx!(hit.base.contact_point_on2, Vec3::new(1.0, 0.0, 0.0));
    assert_approx!(hit.base.penetration_depth, 0.5);
    assert_approx!(hit.base.penetration_axis.normalized(), -Vec3::axis_x());
    assert!(!hit.is_back_face_hit);
}

/// A sphere against a degenerate triangle (a line).
// CPP: CastShapeTests::TestCastSphereVsLineTriangle
#[test]
fn cast_sphere_vs_line_triangle() {
    let hits = cast_sphere(
        1.0,
        Vec3::new(-2.0, 0.0, 0.0),
        Vec3::new(2.0, 0.0, 0.0),
        [Vec3::zero(), Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0)],
        0,
    );
    let hit = &hits[0];
    assert_approx!(hit.fraction, 0.5);
    assert_approx!(hit.base.contact_point_on1, Vec3::zero());
    assert_approx!(hit.base.contact_point_on2, Vec3::zero());
    assert_approx!(hit.base.penetration_depth, 0.0);
    assert_approx!(hit.base.penetration_axis.normalized(), Vec3::axis_x());
    assert!(!hit.is_back_face_hit);
}

/// A sphere against a degenerate triangle (a point).
// CPP: CastShapeTests::TestCastSphereVsPointTriangle
#[test]
fn cast_sphere_vs_point_triangle() {
    let hits = cast_sphere(1.0, Vec3::new(3.0, 0.0, 0.0), Vec3::new(-2.0, 0.0, 0.0), [Vec3::new(1.0, 0.0, 0.0); 3], 0);
    let hit = &hits[0];
    assert_approx!(hit.fraction, 0.5);
    assert_approx!(hit.base.contact_point_on1, Vec3::new(1.0, 0.0, 0.0));
    assert_approx!(hit.base.contact_point_on2, Vec3::new(1.0, 0.0, 0.0));
    assert_approx!(hit.base.penetration_depth, 0.0);
    assert_approx!(hit.base.penetration_axis.normalized(), -Vec3::axis_x());
    assert!(!hit.is_back_face_hit);
}

/// A sphere without movement against a degenerate triangle (a point).
// CPP: CastShapeTests::TestDegenerateCastSphereVsPointTriangle
#[test]
fn degenerate_cast_sphere_vs_point_triangle() {
    let hits = cast_sphere(1.0, Vec3::new(1.5, 0.0, 0.0), Vec3::zero(), [Vec3::new(1.0, 0.0, 0.0); 3], 0);
    let hit = &hits[0];
    assert_eq!(hit.fraction, 0.0);
    assert_approx!(hit.base.contact_point_on1, Vec3::new(0.5, 0.0, 0.0));
    assert_approx!(hit.base.contact_point_on2, Vec3::new(1.0, 0.0, 0.0));
    assert_approx!(hit.base.penetration_depth, 0.5);
    assert_approx!(hit.base.penetration_axis.normalized(), -Vec3::axis_x());
    assert!(!hit.is_back_face_hit);
}
