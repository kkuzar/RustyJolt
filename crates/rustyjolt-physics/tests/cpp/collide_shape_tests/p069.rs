// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::*;
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{JPH_PI, Quat, RMat44, RVec3, Vec4};

/// All hits of `shape1` against `shape2`.
fn collide(
    [shape1, shape2]: [&Shape; 2],
    [transform1, transform2]: [Mat44; 2],
    settings: &CollideShapeSettings,
) -> Vec<CollideShapeResult> {
    let mut collector = AllHitCollisionCollector::<CollideShapeResult, _>::default();
    CollisionDispatch::collide_shape_vs_shape(
        shape1,
        shape2,
        Vec3::one(),
        Vec3::one(),
        &transform1,
        &transform2,
        SubShapeIDCreator::default(),
        SubShapeIDCreator::default(),
        settings,
        &mut collector,
        ShapeFilterArg::default(),
    );
    collector.hits
}

// CPP: CollideShapeTests::TestCollideShapeSphereVsBox
#[test]
fn collide_shape_sphere_vs_box() {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);

    // A box that is scaled by 10 along X and then turned so that X is up
    let cube = BoxShapeSettings::new(Vec3::one(), DEFAULT_CONVEX_RADIUS, None).create().unwrap();
    let scaled = ScaledShapeSettings::new(cube, Vec3::new(10.0, 1.0, 1.0)).create().unwrap();
    let body = c.create_body_with_shape(
        scaled,
        RVec3::new(0.0, 1.0, 0.0),
        Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI),
        EMotionType::Static,
        EMotionQuality::Discrete,
        layers::NON_MOVING,
        EActivation::DontActivate,
    );

    let mut settings = CollideShapeSettings::default();
    settings.base.active_edge_mode = EActiveEdgeMode::CollideWithAll;
    settings.back_face_mode = EBackFaceMode::CollideWithBackFaces;

    // A sphere of radius 1, then the same with scaling at all levels
    let sphere: Shape = SphereShape::new(1.0, None).unwrap().into();
    let small = SphereShape::new(0.1, None).unwrap().into();
    let scaled = ScaledShape::new(small, Vec3::replicate(5.0)).unwrap().into();
    for (shape, scale) in [(sphere, Vec3::one()), (scaled, Vec3::replicate(2.0))] {
        let mut collector = AllHitCollisionCollector::default();
        c.system.get_narrow_phase_query().collide_shape(
            &shape,
            scale,
            RMat44::translation(RVec3::new(0.0, 11.0, 0.0)),
            &settings,
            RVec3::zero(),
            &mut collector,
            &(),
            &(),
            &(),
            ShapeFilterArg::default(),
        );
        let [result] = &collector.hits[..] else { panic!("{} hits", collector.hits.len()) };
        assert_eq!(result.body_id2, body);
        assert_approx!(result.contact_point_on1, Vec3::new(0.0, 10.0, 0.0), 1.0e-4);
        assert_approx!(result.contact_point_on2, Vec3::new(0.0, 11.0, 0.0), 1.0e-4);
        assert_approx!(result.penetration_axis.normalized(), Vec3::new(0.0, -1.0, 0.0), 1.0e-4);
        assert_approx!(result.penetration_depth, 1.0, 1.0e-5);
    }
}

// CPP: CollideShapeTests::TestCollideShapeLongCapsuleVsEmbeddedBox
#[test]
fn collide_shape_long_capsule_vs_embedded_box() {
    let (box_min, box_max) = (Vec3::new(-1.0, -2.0, 0.5), Vec3::new(2.0, -0.5, 3.0));
    let cube = BoxShapeSettings::new(0.5 * (box_max - box_min), DEFAULT_CONVEX_RADIUS, None);
    let box_shape = RotatedTranslatedShapeSettings::new(0.5 * (box_min + box_max), Quat::identity(), cube);
    let box_shape = box_shape.create().unwrap();
    let box_transform = Mat44::with_translation(
        Vec4::new(0.516170502, -0.803887904, -0.295520246, 0.0),
        Vec4::new(0.815010250, 0.354940295, 0.458012700, 0.0),
        Vec4::new(-0.263298869, -0.477264702, 0.838386655, 0.0),
        Vec3::new(-10.2214508, -18.6808319, 40.7468987),
    );

    let (half_height, radius) = (75.0, 1.5);
    let capsule = CapsuleShapeSettings::new(half_height, radius, None);
    let rotation = Quat::new(0.499999970, -0.499999970, -0.499999970, 0.499999970);
    let capsule_shape = RotatedTranslatedShapeSettings::new(Vec3::new(0.0, 0.0, 75.0), rotation, capsule);
    let capsule_shape = capsule_shape.create().unwrap();
    let capsule_transform = Mat44::translation(Vec3::new(-9.68538570, -18.0328083, 41.3212280));

    let mut settings = CollideShapeSettings::default();
    settings.base.active_edge_mode = EActiveEdgeMode::CollideWithAll;
    settings.back_face_mode = EBackFaceMode::CollideWithBackFaces;
    settings.base.collect_faces_mode = ECollectFacesMode::NoFaces;

    let collide_at =
        |box_transform| collide([&capsule_shape, &box_shape], [capsule_transform, box_transform], &settings);
    let hits = collide_at(box_transform);
    let [result] = &hits[..] else { panic!("{} hits", hits.len()) };

    // Moving the box 1% further than the penetration depth ends the collision, 1% less keeps it
    let distance = result.penetration_axis.normalized() * result.penetration_depth;
    assert!(collide_at(Mat44::translation(1.01 * distance) * box_transform).is_empty());
    assert_eq!(collide_at(Mat44::translation(0.99 * distance) * box_transform).len(), 1);
}

/// A triangle without a convex radius and a capsule.
fn triangle_and_capsule(v: [Vec3; 3], half_height: f32, radius: f32) -> [Shape; 2] {
    let triangle = TriangleShape::new(v[0], v[1], v[2], 0.0, None).unwrap();
    [triangle.into(), CapsuleShape::new(half_height, radius, None).unwrap().into()]
}

/// The only hit of the triangle against the capsule, without transforms.
fn parallel_hit([triangle, capsule]: &[Shape; 2]) -> (Vec3, f32) {
    let identity = [Mat44::identity(); 2];
    let hits = collide([triangle, capsule], identity, &CollideShapeSettings::default());
    let [hit] = &hits[..] else { panic!("{} hits", hits.len()) };
    (hit.penetration_axis.normalized(), hit.penetration_depth)
}

// CPP: CollideShapeTests::TestCollideParallelTriangleVsCapsule
#[test]
fn collide_parallel_triangle_vs_capsule() {
    let v = [
        Vec3::new(-0.479988575, -1.36185002, 0.269966960),
        Vec3::new(-0.104996204, 0.388152480, 0.269967079),
        Vec3::new(-0.104996204, -1.36185002, 0.269966960),
    ];
    let radius = 0.37;
    let (axis, depth) = parallel_hit(&triangle_and_capsule(v, 0.5, radius));

    // The center of the capsule is closest to the edge v2 v3. The axis is only in x and z, because the triangle is
    // parallel to the axis of the capsule.
    let mut to_edge = v[2];
    to_edge.set_y(0.0);
    let length = to_edge.length();
    assert_approx!(axis, -to_edge / length);
    assert_approx!(depth, radius - length);
}

// CPP: CollideShapeTests::TestCollideParallelTriangleVsCapsule2
#[test]
fn collide_parallel_triangle_vs_capsule2() {
    let v = [
        Vec3::new(-0.0904417038, -4.72410202, 0.307858467),
        Vec3::new(-0.0904417038, 5.27589798, 0.307857513),
        Vec3::new(9.90955830, 5.27589798, 0.307864189),
    ];
    let radius = 0.42;
    let (axis, depth) = parallel_hit(&triangle_and_capsule(v, 0.675, radius));

    // The closest point is inside the triangle, which is in the XY plane
    assert_approx!(axis, Vec3::new(0.0, 0.0, -1.0));
    assert_approx!(depth, radius - v[0].get_z());
}

// CPP: CollideShapeTests::TestCollideParallelTriangleVsCapsule3
#[test]
fn collide_parallel_triangle_vs_capsule3() {
    let v = [
        Vec3::new(-0.474807739, 17.2921791, 0.212532043),
        Vec3::new(-0.474807739, -2.70782185, 0.212535858),
        Vec3::new(-0.857490540, -2.70782185, -0.711341858),
    ];
    let radius = 0.5;
    let [triangle, capsule] = triangle_and_capsule(v, 0.649999976, radius);

    let settings = CollideShapeSettings { max_separation_distance: 0.120000005, ..Default::default() };
    let mut collector = ClosestHitCollisionCollector::<CollideShapeResult, _>::default();
    CollisionDispatch::collide_shape_vs_shape(
        &capsule,
        &triangle,
        Vec3::one(),
        Vec3::one(),
        &Mat44::identity(),
        &Mat44::identity(),
        SubShapeIDCreator::default(),
        SubShapeIDCreator::default(),
        &settings,
        &mut collector,
        ShapeFilterArg::default(),
    );

    let hit = collector.hit.unwrap();
    let expected_normal = (v[1] - v[0]).cross(v[2] - v[0]).normalized();
    assert_approx!(-hit.penetration_axis.normalized(), expected_normal, 1.0e-6);
    assert_approx!(hit.penetration_depth, radius + v[0].dot(expected_normal), 1.0e-6);
}

// CPP: CollideShapeTests::TestCollideParallelTriangleVsCylinder
#[test]
fn collide_parallel_triangle_vs_cylinder() {
    let cylinder = CylinderShape::new(0.85, 0.25, 0.02, None).unwrap().into();
    let transform = Mat44::translation(Vec3::new(-42.8155518, -4.32299995, 12.1734285));

    let settings = CollideShapeSettings { max_separation_distance: 0.001, ..Default::default() };
    let mut collector = ClosestHitCollisionCollector::<CollideShapeResult, _>::default();
    let (one, id, mut buffers) = (Vec3::one(), SubShapeID::default(), Default::default());
    let identity = Mat44::identity();
    CollideConvexVsTriangles::new(
        &cylinder,
        one,
        one,
        transform,
        identity,
        id,
        &settings,
        &mut collector,
        &mut buffers,
    )
    .collide(
        Vec3::new(-42.7954292, -0.647318780, 12.4227943),
        Vec3::new(-29.9111290, -0.647318780, 12.4227943),
        Vec3::new(-42.7954292, -4.86970234, 12.4227943),
        0,
        id,
    );

    let hit = collector.hit.unwrap();
    assert!(hit.penetration_depth < 1.0e-4);
    assert!(hit.penetration_axis.normalized().is_close(Vec3::axis_z(), 1.0e-12));
}
