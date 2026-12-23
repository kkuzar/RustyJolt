// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use rustyjolt_math::{Mat44, Vec3};
use rustyjolt_physics::*;

/// The corners of a square, counterclockwise.
fn square(size: f32, z: f32) -> [Vec3; 4] {
    [[-size, -size], [size, -size], [size, size], [-size, size]].map(|[x, y]| Vec3::new(x, y, z))
}

// CPP: CastShapeTests::TestCast2DBoxVsBox
#[test]
fn cast_2d_box_vs_box() {
    let box_points = [square(5.0, 1.0), square(5.0, -1.0)].concat();
    let box_shape = ConvexHullShapeSettings::new(box_points, 0.0, None).create().unwrap();
    let cast_shape = ConvexHullShapeSettings::new(square(1.0, 0.0).into(), 0.0, None).create().unwrap();

    // The 2d box cast touches the surface of the box at the start and moves into it
    let settings = ShapeCastSettings { return_deepest_point: true, ..Default::default() };
    let start = Mat44::translation(Vec3::new(0.0, 0.0, 1.0));
    let shape_cast = ShapeCast::new(&cast_shape, Vec3::one(), start, Vec3::new(0.0, 0.0, -10.0));
    let mut collector = ClosestHitCollisionCollector::default();
    CollisionDispatch::cast_shape_vs_shape_local_space(
        &shape_cast,
        &settings,
        &box_shape,
        Vec3::one(),
        ShapeFilterArg::default(),
        &Mat44::identity(),
        SubShapeIDCreator::default(),
        SubShapeIDCreator::default(),
        &mut collector,
    );

    let hit = collector.hit.unwrap();
    assert_eq!(hit.fraction, 0.0);
    assert_approx!(hit.base.penetration_axis.normalized(), Vec3::new(0.0, 0.0, -1.0));
    assert_approx!(hit.base.penetration_depth, 0.0);
    assert_approx!(hit.base.contact_point_on1, Vec3::new(0.0, 0.0, 1.0), 1.0e-4);
    assert_approx!(hit.base.contact_point_on2, Vec3::new(0.0, 0.0, 1.0), 1.0e-4);
}
