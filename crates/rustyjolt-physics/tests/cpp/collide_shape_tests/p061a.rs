// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::*;
use rustyjolt_geometry::{EPAPenetrationDepth, PenetrationStatus, TriangleConvexSupport};
use rustyjolt_math::{JPH_PI, degrees_to_radians};

// CPP: CollideShapeTests::BoxVsConvexHullNoConvexRadius
#[test]
fn box_vs_convex_hull_no_convex_radius() {
    let separation_distance = 0.001;
    let box_separation_from_hull = 0.5 * separation_distance;
    let hull_height = 0.25;

    // Box with no convex radius
    let box_shape = BoxShapeSettings::new(Vec3::new(0.25, 0.75, 0.375), 0.0, None).create().unwrap();

    // Convex hull (also a box) with no convex radius
    let hull_points = vec![
        Vec3::new(-2.5, -hull_height, -1.5),
        Vec3::new(-2.5, hull_height, -1.5),
        Vec3::new(2.5, -hull_height, -1.5),
        Vec3::new(-2.5, -hull_height, 1.5),
        Vec3::new(-2.5, hull_height, 1.5),
        Vec3::new(2.5, hull_height, -1.5),
        Vec3::new(2.5, -hull_height, 1.5),
        Vec3::new(2.5, hull_height, 1.5),
    ];
    let hull_shape = ConvexHullShapeSettings::new(hull_points, 0.0, None).create().unwrap();

    let mut angle = 0.0;
    for _ in 0..481 {
        // Slowly rotate both box and convex hull
        angle += degrees_to_radians(45.0) / 60.0;
        let hull_transform = Mat44::rotation_y(angle);
        let box_local_translation = Mat44::translation(Vec3::new(0.1, 1.0 + box_separation_from_hull, -0.5));
        let box_local_rotation = Mat44::rotation_y(degrees_to_radians(-45.0));
        let box_local_transform = box_local_translation * box_local_rotation;
        let box_transform = hull_transform * box_local_transform;

        let settings = CollideShapeSettings { max_separation_distance: separation_distance, ..Default::default() };
        let mut collector = ClosestHitCollisionCollector::default();
        CollisionDispatch::collide_shape_vs_shape(
            &box_shape,
            &hull_shape,
            Vec3::one(),
            Vec3::one(),
            &box_transform,
            &hull_transform,
            SubShapeIDCreator::default(),
            SubShapeIDCreator::default(),
            &settings,
            &mut collector,
            ShapeFilterArg::default(),
        );

        // Check that there was a hit and that the contact normal is correct
        let hit: CollideShapeResult = collector.hit.unwrap();
        assert_approx!(hit.contact_point_on1.get_y(), hull_height + box_separation_from_hull, 1.0e-3);
        assert_approx!(hit.contact_point_on2.get_y(), hull_height);
        assert_approx!(hit.penetration_axis.normalized_or(Vec3::zero()), -Vec3::axis_y(), 1.0e-3);
    }

    assert!(angle >= 2.0 * JPH_PI);
}

// CPP: CollideShapeTests::TestCollideShapeSmallTriangleVsLargeBox
#[test]
fn collide_shape_small_triangle_vs_large_box() {
    // The vertices of the triangle and of the oriented box
    #[expect(clippy::excessive_precision, reason = "the numbers of C++")]
    const VERTICES: [Vec3; 11] = [
        Vec3::new(-81.5637589, -126.987244, -146.771729),
        Vec3::new(-81.8749924, -127.270691, -146.544403),
        Vec3::new(-81.6972275, -127.383545, -146.773254),
        Vec3::new(125.932892, -374.712250, 364.192169),
        Vec3::new(319.492218, -73.2614441, 475.009613),
        Vec3::new(-122.277550, -152.200287, 192.441437),
        Vec3::new(71.2817841, 149.250519, 303.258881),
        Vec3::new(-77.8921967, -359.410797, 678.579712),
        Vec3::new(115.667137, -57.9600067, 789.397095),
        Vec3::new(-326.102631, -136.898834, 506.828949),
        Vec3::new(-132.543304, 164.551971, 617.646362),
    ];
    let (triangle, oriented_box) = VERTICES.split_at(3);
    let convex_hull = ConvexHullShapeSettings::new(oriented_box.into(), 0.0, None).create().unwrap();

    // Create triangle support function
    let triangle = TriangleConvexSupport([triangle[0], triangle[1], triangle[2]]);

    // Create the convex hull support function
    let mut buffer = SupportBuffer::default();
    let support =
        convex_hull.get_support_function(ESupportMode::IncludeConvexRadius, &mut buffer, Vec3::one()).unwrap();

    // Triangle is close enough to make GJK report indeterminate
    let mut penetration_axis = Vec3::axis_x();
    let mut pen_depth = EPAPenetrationDepth::default();
    let status = pen_depth.get_penetration_depth_step_gjk(
        &support,
        support.get_convex_radius(),
        &triangle,
        0.0,
        DEFAULT_COLLISION_TOLERANCE,
        &mut penetration_axis,
    );
    assert!(matches!(status, PenetrationStatus::Indeterminate));

    // But there should not be an actual collision
    let points = pen_depth.get_penetration_depth_step_epa(
        &support,
        &triangle,
        DEFAULT_PENETRATION_TOLERANCE,
        &mut penetration_axis,
    );
    assert!(points.is_none());
}
