// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{JPH_PI, Mat44, Quat, RMat44, RVec3, Vec3};
use rustyjolt_physics::*;

const EDGE_LENGTH: f32 = 4.0;

/// Our default triangle.
const TRIANGLE: [Vec3; 3] = [Vec3::zero(), Vec3::new(0.0, 0.0, EDGE_LENGTH), Vec3::new(EDGE_LENGTH, 0.0, 0.0)];

/// Tests a sphere with a collider.
type Collide = fn(&Shape, Mat44, Mat44, SubShapeID, &CollideShapeSettings, &mut CollideShapeCollector, u8, SubShapeID);

fn collide_convex(
    sphere: &Shape,
    transform1: Mat44,
    transform2: Mat44,
    id1: SubShapeID,
    settings: &CollideShapeSettings,
    collector: &mut CollideShapeCollector,
    active_edges: u8,
    id2: SubShapeID,
) {
    let (one, [v0, v1, v2], mut buffers) = (Vec3::one(), TRIANGLE, Default::default());
    CollideConvexVsTriangles::new(sphere, one, one, transform1, transform2, id1, settings, collector, &mut buffers)
        .collide(v0, v1, v2, active_edges, id2);
}

fn collide_sphere(
    sphere: &Shape,
    transform1: Mat44,
    transform2: Mat44,
    id1: SubShapeID,
    settings: &CollideShapeSettings,
    collector: &mut CollideShapeCollector,
    active_edges: u8,
    id2: SubShapeID,
) {
    let (one, [v0, v1, v2], sphere) = (Vec3::one(), TRIANGLE, sphere.as_sphere().unwrap());
    CollideSphereVsTriangles::new(sphere, one, one, transform1, transform2, id1, settings, collector).collide(
        v0,
        v1,
        v2,
        active_edges,
        id2,
    );
}

/// Tests a sphere with a body that has the triangle, or a mesh with only the triangle, as its shape.
fn collide_body(
    is_mesh: bool,
    position: Vec3,
    rotation: Quat,
    sphere: &Shape,
    sphere_transform: Mat44,
    settings: &CollideShapeSettings,
) -> (BodyID, Vec<CollideShapeResult>) {
    let [v1, v2, v3] = TRIANGLE;
    let shape = if is_mesh {
        MeshShapeSettings::new(&[Triangle::new(v1, v2, v3, 0, 0)], Vec::new()).create()
    } else {
        TriangleShapeSettings::new(v1, v2, v3, 0.0, None).create()
    };
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let body = c.create_body_with_shape(
        shape.unwrap(),
        RVec3::from(position),
        rotation,
        EMotionType::Static,
        EMotionQuality::Discrete,
        layers::NON_MOVING,
        EActivation::DontActivate,
    );
    let mut collector = AllHitCollisionCollector::default();
    c.system.get_narrow_phase_query().collide_shape(
        sphere,
        Vec3::one(),
        RMat44::from(sphere_transform),
        settings,
        RVec3::zero(),
        &mut collector,
        &(),
        &(),
        &(),
        ShapeFilterArg::default(),
    );
    (body, collector.hits)
}

fn check_collision_no_hit(
    collide: Collide,
    settings: &CollideShapeSettings,
    center: Vec3,
    radius: f32,
    active_edges: u8,
) {
    let sphere = SphereShape::new(radius, None).unwrap().into();
    let (transform, identity, id) = (Mat44::translation(center), Mat44::identity(), SubShapeID::default());
    let mut collector = AllHitCollisionCollector::<CollideShapeResult, _>::default();
    collide(&sphere, transform, identity, id, settings, &mut collector, active_edges, id);
    assert!(!collector.had_hit());

    // A triangle shape, and a mesh with one triangle, has all edges active, so only test if all edges are active
    if active_edges == 0b111 {
        for is_mesh in [false, true] {
            let (_, hits) = collide_body(is_mesh, Vec3::zero(), Quat::identity(), &sphere, transform, settings);
            assert!(hits.is_empty());
        }
    }
}

/// `expected`: the contact on 1, the contact on 2 and the penetration axis.
fn check_collision(
    collide: Collide,
    settings: &CollideShapeSettings,
    center: Vec3,
    radius: f32,
    active_edges: u8,
    expected: [Vec3; 3],
    expected_penetration_depth: f32,
) {
    let sphere = SphereShape::new(radius, None).unwrap().into();

    // A semi random transform for the triangle
    let translation = Vec3::new(1.0, 2.0, 3.0);
    let rotation = Quat::rotation(Vec3::axis_x(), 0.25 * JPH_PI);
    let transform = Mat44::rotation_translation(rotation, translation);
    let inv_transform = transform.inversed_rotation_translation();

    // The transform for the sphere
    let sphere_transform = transform * Mat44::translation(center);

    // Transform incoming settings
    let mut settings = *settings;
    settings.base.active_edge_movement_direction = transform.multiply_3x3(settings.base.active_edge_movement_direction);

    let check = |hits: &[CollideShapeResult]| {
        let [hit] = hits else { panic!("{} hits", hits.len()) };
        let axis = transform.multiply_3x3_transposed(hit.penetration_axis).normalized();
        assert_approx!(inv_transform * hit.contact_point_on1, expected[0], 1.0e-4);
        assert_approx!(inv_transform * hit.contact_point_on2, expected[1], 1.0e-4);
        assert_approx!(axis, expected[2].normalized(), 1.0e-4);
        assert_approx!(hit.penetration_depth, expected_penetration_depth, 1.0e-4);
    };

    // Test the specified collider
    let [id1, id2] = [123, 456].map(SubShapeID::from_value);
    let mut collector = AllHitCollisionCollector::<CollideShapeResult, _>::default();
    collide(&sphere, sphere_transform, transform, id1, &settings, &mut collector, active_edges, id2);
    check(&collector.hits);
    let hit = &collector.hits[0];
    assert_eq!((hit.body_id2, hit.sub_shape_id1, hit.sub_shape_id2), (BodyID::default(), id1, id2));

    // A triangle shape, and a mesh with one triangle, has all edges active, so only test if all edges are active
    if active_edges == 0b111 {
        for is_mesh in [false, true] {
            let (body, hits) = collide_body(is_mesh, translation, rotation, &sphere, sphere_transform, &settings);
            check(&hits);
            assert_eq!((hits[0].body_id2, hits[0].sub_shape_id1), (body, SubShapeID::default()));
            // We don't really know what sub shape ID a triangle in the mesh will get, but it should not be invalid
            assert_eq!(hits[0].sub_shape_id2 == SubShapeID::default(), !is_mesh);
        }
    }
}

fn test_convex_vs_triangles(collide: Collide) {
    const RADIUS: f32 = 0.5;
    const DISTANCE_TO_TRIANGLE: f32 = 0.1;
    const EPSILON: f32 = 1.0e-6; // A small epsilon to ensure we hit the front side
    const MAX_SEPARATION_DISTANCE: f32 = 0.5;
    const SEPARATION_DISTANCE: f32 = 0.1;
    let (radius_rs2, distance_rs2) = (RADIUS / 2.0_f32.sqrt(), DISTANCE_TO_TRIANGLE / 2.0_f32.sqrt());
    let v = Vec3::new;

    // Loop over all possible active edge combinations
    for active_edges in 0..=0b111 {
        let no_hit = |settings: &CollideShapeSettings, center: Vec3| {
            check_collision_no_hit(collide, settings, center, RADIUS, active_edges);
        };
        let hit = |settings: &CollideShapeSettings, center: Vec3, expected: [Vec3; 3], depth: f32| {
            check_collision(collide, settings, center, RADIUS, active_edges, expected, depth);
        };

        // Settings with and without back faces, and with max separation distance
        let mut settings =
            CollideShapeSettings { back_face_mode: EBackFaceMode::CollideWithBackFaces, ..Default::default() };
        let settings_no_bf =
            CollideShapeSettings { back_face_mode: EBackFaceMode::IgnoreBackFaces, ..Default::default() };
        let settings_max_distance =
            CollideShapeSettings { max_separation_distance: MAX_SEPARATION_DISTANCE, ..settings };

        // In front of the triangle, then behind it
        let interior = v(0.25 * EDGE_LENGTH, 0.0, 0.25 * EDGE_LENGTH);
        let depth = RADIUS - DISTANCE_TO_TRIANGLE;
        for side in [1.0, -1.0] {
            let up = v(0.0, side, 0.0);

            // There should be no hit
            let center = interior + (RADIUS + SEPARATION_DISTANCE) * up;
            no_hit(&settings, center);

            // But if there's a max separation distance there should be
            let expected = [center - RADIUS * up, interior, -up];
            hit(&settings_max_distance, center, expected, -SEPARATION_DISTANCE);

            // But if we go beyond the separation distance we should again have no hit
            no_hit(&settings_max_distance, interior + (RADIUS + MAX_SEPARATION_DISTANCE + SEPARATION_DISTANCE) * up);

            // Hit interior
            let center = interior + DISTANCE_TO_TRIANGLE * up;
            let expected = [center - RADIUS * up, interior, -up];
            hit(&settings, center, expected, depth);
            if side > 0.0 {
                // Ignore back faces should not matter
                hit(&settings_no_bf, center, expected, depth);
            } else {
                // Back face hit should be filtered
                no_hit(&settings_no_bf, center);
            }
        }

        // Loop over possible active edge movement direction permutations: disable the system, move into the triangle (this
        // should always give us the normal from the edge), move out of the triangle (we should always get the normal of the
        // triangle)
        for (movement_direction, y) in [0.0, -1.0, 1.0].into_iter().enumerate() {
            settings.base.active_edge_movement_direction = v(0.0, y, 0.0);

            // Hit edge 1, 2 and 3, then vertex 1, 2 and 3: the edges of which one must be active, the point on the triangle,
            // and the direction to the sphere with its length on each axis
            let (d, r, d2, r2) = (DISTANCE_TO_TRIANGLE, RADIUS, distance_rs2, radius_rs2);
            for (edges, point, out, distance, radius) in [
                (0b001, v(0.0, 0.0, 0.5 * EDGE_LENGTH), v(-1.0, 0.0, 0.0), d, r),
                (0b010, v(0.5 * EDGE_LENGTH, 0.0, 0.5 * EDGE_LENGTH), v(1.0, 0.0, 1.0), d2, r2),
                (0b100, v(0.5 * EDGE_LENGTH, 0.0, 0.0), v(0.0, 0.0, -1.0), d, r),
                (0b101, v(0.0, 0.0, 0.0), v(-1.0, 0.0, -1.0), d2, r2),
                (0b011, v(0.0, 0.0, EDGE_LENGTH), v(-1.0, 0.0, 1.0), d2, r2),
                (0b110, v(EDGE_LENGTH, 0.0, 0.0), v(1.0, 0.0, -1.0), d2, r2),
            ] {
                let center = point + distance * out + v(0.0, EPSILON, 0.0);
                let is_active = active_edges & edges != 0 || movement_direction == 1;
                let axis = if is_active { -out } else { v(0.0, -1.0, 0.0) };
                hit(&settings, center, [center - radius * out, point, axis], depth);
            }
        }
    }
}

// CPP: ConvexVsTrianglesTest::TestConvexVsTriangles
#[test]
fn convex_vs_triangles() {
    test_convex_vs_triangles(collide_convex);
}

// CPP: ConvexVsTrianglesTest::TestSphereVsTriangles
#[test]
fn sphere_vs_triangles() {
    test_convex_vs_triangles(collide_sphere);
}

// CPP: ConvexVsTrianglesTest::TestCapsuleVsNeedleTriangle
#[test]
fn capsule_vs_needle_triangle() {
    let radius = 0.3;
    let capsule = CapsuleShape::new(0.5, radius, None).unwrap().into();

    let v0 = Vec3::new(0.252283931, -172.936920, -0.093847394);
    let v1 = Vec3::new(0.242991686, 27.608593, -0.127187848);
    let v2 = Vec3::new(0.228017807, 27.608591, -0.140446782);

    let (one, identity, id, mut buffers) = (Vec3::one(), Mat44::identity(), SubShapeID::default(), Default::default());
    let settings = CollideShapeSettings::default();
    let mut collector = AllHitCollisionCollector::<CollideShapeResult, _>::default();
    CollideConvexVsTriangles::new(&capsule, one, one, identity, identity, id, &settings, &mut collector, &mut buffers)
        .collide(v0, v1, v2, 0b11, id);

    let [hit] = &collector.hits[..] else { panic!("{} hits", collector.hits.len()) };

    // Without the fix, point 2 snaps to a far vertex of the triangle, about 100 m from point 1
    assert!(hit.penetration_depth > 0.0);
    assert!(hit.penetration_depth < radius);

    // Point 2 must be close to point 1
    assert!((hit.contact_point_on2 - hit.contact_point_on1).length() < radius);

    // The penetration axis must point from the capsule to the triangle, against its normal
    assert!(hit.penetration_axis.dot((v1 - v0).cross(v2 - v0)) < 0.0);
}
