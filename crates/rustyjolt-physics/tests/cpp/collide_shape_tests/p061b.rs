// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use rustyjolt_math::{Mat44, Vec3};
use rustyjolt_physics::*;

type Collector = ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>;

/// Collides a sphere with radius 1 or a box from -1 to 1, both at X = 2.5, with a triangle without active edges. Tests the
/// depth, the point on the shape and the axis.
fn check(shape: Shape, [v0, v1, v2]: [Vec3; 3], expected_point1: Vec3, expected_axis: Vec3) {
    let transform = Mat44::translation(Vec3::new(2.5, 0.0, 0.0));
    let (one, identity, id) = (Vec3::one(), Mat44::identity(), SubShapeID::default());
    let (settings, mut collector, mut buffers) =
        (CollideShapeSettings::default(), Collector::default(), Default::default());
    if let Some(sphere) = shape.as_sphere() {
        CollideSphereVsTriangles::new(sphere, one, one, transform, identity, id, &settings, &mut collector)
            .collide(v0, v1, v2, 0, id);
    } else {
        CollideConvexVsTriangles::new(
            &shape,
            one,
            one,
            transform,
            identity,
            id,
            &settings,
            &mut collector,
            &mut buffers,
        )
        .collide(v0, v1, v2, 0, id);
    }

    let hit = collector.hit.unwrap();
    assert_approx!(hit.penetration_depth, 0.5);
    assert_approx!(hit.contact_point_on1, expected_point1);
    assert!(hit.penetration_axis.normalized().is_close(expected_axis, 1.0e-12));
}

fn unit_box() -> Shape {
    BoxShape::new(Vec3::replicate(1.0), DEFAULT_CONVEX_RADIUS, None).unwrap().into()
}

fn unit_sphere() -> Shape {
    SphereShape::new(1.0, None).unwrap().into()
}

/// A triangle that is a line.
fn line() -> [Vec3; 3] {
    [Vec3::zero(), Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0)]
}

/// A triangle that is a point.
fn point() -> [Vec3; 3] {
    [Vec3::new(3.0, 0.0, 0.0); 3]
}

// CPP: CollideShapeTests::TestCollideBoxVsLineTriangle
#[test]
fn collide_box_vs_line_triangle() {
    check(unit_box(), line(), Vec3::new(1.5, 0.0, 0.0), -Vec3::axis_x());
}

// CPP: CollideShapeTests::TestCollideBoxVsPointTriangle
#[test]
fn collide_box_vs_point_triangle() {
    check(unit_box(), point(), Vec3::new(3.5, 0.0, 0.0), Vec3::axis_x());
}

// CPP: CollideShapeTests::TestCollideSphereVsLineTriangle
#[test]
fn collide_sphere_vs_line_triangle() {
    check(unit_sphere(), line(), Vec3::new(1.5, 0.0, 0.0), -Vec3::axis_x());
}

// CPP: CollideShapeTests::TestCollideSphereVsPointTriangle
#[test]
fn collide_sphere_vs_point_triangle() {
    check(unit_sphere(), point(), Vec3::new(3.5, 0.0, 0.0), Vec3::axis_x());
}

fn triangle(v1: [f32; 3], v2: [f32; 3], v3: [f32; 3]) -> Shape {
    let [v1, v2, v3] = [v1, v2, v3].map(|[x, y, z]| Vec3::new(x, y, z));
    TriangleShape::new(v1, v2, v3, 0.0, None).unwrap().into()
}

fn collide(
    shape1: &Shape,
    shape2: &Shape,
    transform2: &Mat44,
    settings: &CollideShapeSettings,
) -> Option<CollideShapeResult> {
    let mut collector = Collector::default();
    CollisionDispatch::collide_shape_vs_shape(
        shape1,
        shape2,
        Vec3::one(),
        Vec3::one(),
        &Mat44::identity(),
        transform2,
        SubShapeIDCreator::default(),
        SubShapeIDCreator::default(),
        settings,
        &mut collector,
        ShapeFilterArg::default(),
    );
    collector.hit
}

/// Extreme values of the maximum separation distance, see <https://github.com/jrouwe/JoltPhysics/discussions/1379>.
// CPP: CollideShapeTests::TestTriangleVsBoxLargeSeparationDistance
#[test]
fn triangle_vs_box_large_separation_distance() {
    const TRIANGLE_X: f32 = -0.1;
    const HALF_EXTENT: f32 = 10.0;
    let triangle_shape = triangle([TRIANGLE_X, -10.0, 10.0], [TRIANGLE_X, -10.0, -10.0], [TRIANGLE_X, 10.0, 0.0]);
    let box_shape = BoxShape::new(Vec3::replicate(HALF_EXTENT), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    let distances = [0.0, 0.5, 1.0, 5.0, 10.0, 50.0, 100.0, 500.0, 1000.0, 5000.0, 10000.0];
    for x in distances {
        for max_separation_distance in distances {
            let settings = CollideShapeSettings { max_separation_distance, ..Default::default() };
            let transform2 = Mat44::translation(Vec3::new(x, 0.0, 0.0));
            let expected_penetration = TRIANGLE_X - (x - HALF_EXTENT);
            match collide(&triangle_shape, &box_shape, &transform2, &settings) {
                Some(hit) => {
                    assert_approx!(expected_penetration, hit.penetration_depth, 1.0e-3);
                    // C++ tests the axis when there is no hit: a value that was never set, so what the last hit left there
                    assert_approx!(hit.penetration_axis.normalized_or(Vec3::zero()), Vec3::axis_x(), 1.0e-5);
                }
                None => assert!(expected_penetration < -max_separation_distance),
            }
        }
    }
}

// CPP: CollideShapeTests::TestCollideTriangleVsTriangle
#[test]
fn collide_triangle_vs_triangle() {
    const PENETRATION: f32 = 0.01;

    // A triangle centered around the origin in the XZ plane
    let t1 = triangle([-1.0, 0.0, 1.0], [1.0, 0.0, 1.0], [0.0, 0.0, -1.0]);

    // A triangle in the XY plane with its tip just pointing in the origin
    let t2 = triangle([-1.0, 1.0, 0.0], [1.0, 1.0, 0.0], [0.0, -PENETRATION, 0.0]);

    let hit = collide(&t1, &t2, &Mat44::identity(), &CollideShapeSettings::default()).unwrap();
    assert_approx!(hit.contact_point_on1, Vec3::zero());
    assert_approx!(hit.contact_point_on2, Vec3::new(0.0, -PENETRATION, 0.0));
    assert_approx!(hit.penetration_depth, PENETRATION);
    assert_approx!(hit.penetration_axis.normalized(), Vec3::new(0.0, 1.0, 0.0));
}
