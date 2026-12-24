// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::contact_listener_tests::logging_contact_listener::{EType, LoggingContactListener};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use std::collections::BTreeSet;
use std::sync::Arc;

/// Checks that shapes without a size rest on a floor.
fn check_rests_on_floor(shapes: impl IntoIterator<Item = Shape>) {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    c.create_floor();

    // Override speculative contact distance and penetration slop to 0 so that we land exactly at (0, 0, 0)
    c.system.set_physics_settings(PhysicsSettings {
        speculative_contact_distance: 0.0,
        penetration_slop: 0.0,
        ..Default::default()
    });

    // Create bodies and check they land on the floor
    let mut settings = BodyCreationSettings::default();
    settings.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
    settings.mass_properties_override = MassProperties { mass: 1.0, inertia: Mat44::identity() };
    settings.object_layer = layers::MOVING;
    let create = |(shape, x): (Shape, u8)| {
        settings.set_shape(shape);
        settings.position = RVec3::new(x.into(), 1.0, 0.0);
        (c.create_body(&settings, EActivation::Activate), RVec3::new(x.into(), 0.0, 0.0))
    };
    let bodies: Vec<_> = shapes.into_iter().zip(0..).map(create).collect();
    c.simulate(1.0, || ());
    for (body, expected) in bodies {
        assert_approx!(c.system.get_body_interface().get_position(body), expected);
    }
}

// CPP: ShapeTests::TestCylinderShape
#[test]
fn cylinder_shape() {
    let create = |half_height, radius, convex_radius| {
        CylinderShapeSettings::new(half_height, radius, convex_radius, None).create()
    };

    // Check half height, radius and convex radius must be positive
    assert!(create(-1.0, 1.0, 1.0).is_err());
    assert!(create(1.0, -1.0, 1.0).is_err());
    assert!(create(1.0, 1.0, -1.0).is_err());

    // Create zero sized cylinder, and another one by using a different constructor
    let cylinders = [create(0.0, 0.0, 1.0).unwrap(), CylinderShape::new(0.0, 0.0, 1.0, None).unwrap().into()];

    // Check convex radius is adjusted to zero
    for cylinder in &cylinders {
        assert_eq!(cylinder.as_cylinder().unwrap().get_convex_radius(), 0.0);
    }

    check_rests_on_floor(cylinders);
}

// CPP: ShapeTests::TestTaperedCylinderShape
#[test]
fn tapered_cylinder_shape() {
    // Top != bottom or else we'll be creating a CylinderShape instead
    let create = |half_height, top_radius, bottom_radius, convex_radius| {
        TaperedCylinderShapeSettings::new(half_height, top_radius, bottom_radius, convex_radius, None).create()
    };

    // Check half height, top radius, bottom radius and convex radius must be positive
    assert!(create(-1.0, 1.0, 0.1, 1.0).is_err());
    assert!(create(1.0, -1.0, 0.1, 1.0).is_err());
    assert!(create(1.0, 1.0, -0.1, 1.0).is_err());
    assert!(create(1.0, 1.0, 0.1, -1.0).is_err());

    // Create zero sized cylinder
    let cylinder = create(1.0e-12, 0.0, 1.0e-12, 1.0).unwrap();

    // Check convex radius is adjusted to zero
    assert_eq!(cylinder.as_tapered_cylinder().unwrap().get_convex_radius(), 0.0);

    check_rests_on_floor([cylinder]);
}

/// Repro for #2262: a short upright capsule/tapered capsule/cylinder on a large static box must not produce far contact
/// points
// CPP: ShapeTests::TestShortCapsuleOnBoxManifold
#[test]
fn short_capsule_on_box_manifold() {
    const TOLERANCE: f32 = 1.0e-3;

    // Specific cases from issue #2262 plus tapered capsule, cylinder, and tapered cylinder variants
    let capsule = |half_height, radius| CapsuleShape::new(half_height, radius, None).unwrap().into();
    let cylinder = CylinderShape::new(0.0031, 0.0088, 0.001, None).unwrap().into();
    let cases: [(Shape, _); 6] = [
        (capsule(0.0031, 0.0088), Quat::identity()),
        (capsule(0.009, 0.009), Quat::identity()),
        (capsule(0.0031, 0.0088), Quat::rotation(Vec3::new(1.0, 0.0, -1.0).normalized(), 1.0e-4)),
        (TaperedCapsuleShapeSettings::new(0.0031, 0.0088, 0.007, None).create().unwrap(), Quat::identity()),
        (cylinder, Quat::rotation(Vec3::axis_z(), 0.49 * JPH_PI)),
        (
            TaperedCylinderShapeSettings::new(0.02, 0.002, 0.02, 0.001, None).create().unwrap(),
            Quat::rotation(Vec3::axis_z(), 0.25 * JPH_PI),
        ),
    ];

    for (shape, rotation) in cases {
        let c = PhysicsTestContext::new(1.0 / 60.0, 1);
        let listener = Arc::new(LoggingContactListener::default());
        c.system.set_contact_listener(Some(listener.clone()));

        c.create_floor(); // 200 x 2 x 200 box at (0, -1, 0), top face at y = 0
        let settings = BodyCreationSettings::new(shape, RVec3::zero(), rotation, EMotionType::Dynamic, layers::MOVING);
        let body = c.create_body(&settings, EActivation::Activate);

        // Contact points must lie within the bounds of the body before the step (the floor is much larger so this is the
        // tightest bound)
        let mut bounds = c.system.get_body_lock_interface().read(body).unwrap().body().get_world_space_bounds();
        bounds.expand_by(Vec3::replicate(TOLERANCE));

        c.simulate_single_step();

        let log = listener.take();
        let entry = log.iter().find(|entry| entry.kind == EType::Add).unwrap();
        let manifold = entry.manifold.as_ref().unwrap();
        assert!(!manifold.relative_contact_points_on1.is_empty());
        for i in 0..manifold.relative_contact_points_on1.len() {
            let p1 = manifold.get_world_space_contact_point_on1(i);
            let p2 = manifold.get_world_space_contact_point_on2(i);
            assert!(p1[1].abs() < 1.0e-3, "{p1:?}"); // On the top face of the floor
            assert!(bounds.contains(p1) && bounds.contains(p2), "{p1:?} {p2:?}");
        }
    }
}

/// Checks that the triangles are a closed, outward facing mesh with all vertices on the surface of the shape.
/// `distance_to_surface` receives the vertex in shape space (i.e. not relative to the center of mass) and should return 0 if
/// the vertex is on the surface. The volume of the mesh divided by that of the shape must be in the range.
fn check_closed_triangle_mesh(
    shape: &Shape,
    expected_num_triangles: usize,
    volume_fraction: [f32; 2],
    distance_to_surface: impl Fn(Vec3) -> f32,
) {
    const MAX_TRIANGLES: usize = Shape::GET_TRIANGLES_MIN_TRIANGLES_REQUESTED;
    let com = shape.get_center_of_mass();
    let mut context = shape.get_triangles_start(&AABox::biggest(), Vec3::zero(), Quat::identity(), Vec3::one());

    let mut unique_vertices: Vec<Vec3> = Vec::new();
    let mut edges = BTreeSet::new();
    let mut num_triangles = 0;
    let mut volume = 0.0;
    loop {
        let mut vertices = [Float3::default(); MAX_TRIANGLES * 3];
        let count = context.get_triangles_next(MAX_TRIANGLES, &mut vertices, None);
        if count == 0 {
            break;
        }
        num_triangles += count;

        for triangle in vertices[..3 * count].as_chunks::<3>().0.iter() {
            let v = [0, 1, 2].map(|i| Vec3::from(triangle[i]));
            let index = v.map(|v| {
                // Check that the vertex is on the surface
                assert!(distance_to_surface(v + com).abs() < 1.0e-5, "{v:?}");

                // Find unique vertex index
                unique_vertices.iter().position(|u| u.is_close(v, 1.0e-10)).unwrap_or_else(|| {
                    unique_vertices.push(v);
                    unique_vertices.len() - 1
                })
            });

            // Check that the triangle is not degenerate and facing outwards
            let normal = (v[1] - v[0]).cross(v[2] - v[0]);
            assert!(normal.length() > 1.0e-4);
            assert!(normal.dot(v[0] + v[1] + v[2]) > 0.0);

            // Accumulate volume (divergence theorem)
            volume += v[0].dot(v[1].cross(v[2])) / 6.0;

            for i in 0..3 {
                assert!(edges.insert((index[i], index[(i + 1) % 3])));
            }
        }
    }
    assert_eq!(num_triangles, expected_num_triangles);

    // Check that the mesh is closed: every edge is used exactly once in each direction
    assert!(edges.iter().all(|&(a, b)| edges.contains(&(b, a))));

    // Check the volume of the mesh
    let [min, max] = volume_fraction.map(|fraction| fraction * shape.get_volume());
    assert!(volume >= min && volume <= max, "{volume} is not in {min}..={max}");
}

// CPP: ShapeTests::TestConvexShapeGetTriangles
#[test]
fn convex_shape_get_triangles() {
    const RADIUS: f32 = 2.0;
    const HALF_HEIGHT: f32 = 1.5;

    // The meshes of curved shapes are inscribed in the shape so their volume is slightly smaller
    let curved = [0.89, 1.0];
    let xz_length = |v: Vec3| Vec3::new(v.get_x(), 0.0, v.get_z()).length();
    let center = |y| Vec3::new(0.0, y, 0.0);

    let sphere = SphereShape::new(RADIUS, None).unwrap().into();
    check_closed_triangle_mesh(&sphere, 128, curved, |v| v.length() - RADIUS);

    let half_extent = Vec3::new(1.0, 2.0, 3.0);
    let cube = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    check_closed_triangle_mesh(&cube, 12, [0.9999, 1.0001], |v| (v.abs() - half_extent).reduce_max());

    let cylinder = CylinderShape::new(HALF_HEIGHT, RADIUS, DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    check_closed_triangle_mesh(&cylinder, 32, curved, |v| {
        std_max(v.get_y().abs() - HALF_HEIGHT, xz_length(v) - RADIUS)
    });

    let capsule = CapsuleShape::new(HALF_HEIGHT, RADIUS, None).unwrap().into();
    check_closed_triangle_mesh(&capsule, 160, curved, |v| {
        (v - center(clamp(v.get_y(), -HALF_HEIGHT, HALF_HEIGHT))).length() - RADIUS
    });

    for top_radius in [1.0, 2.0] {
        let bottom_radius = 3.0 - top_radius;

        let tapered_cylinder =
            TaperedCylinderShapeSettings::new(HALF_HEIGHT, top_radius, bottom_radius, DEFAULT_CONVEX_RADIUS, None);
        check_closed_triangle_mesh(&tapered_cylinder.create().unwrap(), 28, curved, |v| {
            let fraction = (v.get_y() + HALF_HEIGHT) / (2.0 * HALF_HEIGHT);
            let radius = bottom_radius + fraction * (top_radius - bottom_radius);
            std_max(v.get_y().abs() - HALF_HEIGHT, xz_length(v) - radius)
        });

        // The vertices are the support points of the shape, so they lie on either the top or the bottom sphere
        let tapered_capsule = TaperedCapsuleShapeSettings::new(HALF_HEIGHT, top_radius, bottom_radius, None);
        check_closed_triangle_mesh(&tapered_capsule.create().unwrap(), 128, curved, |v| {
            std_min(
                (v - center(HALF_HEIGHT)).length() - top_radius,
                (v - center(-HALF_HEIGHT)).length() - bottom_radius,
            )
        });
    }
}

// CPP: ShapeTests::TestTaperedCapsuleVolume
#[test]
fn tapered_capsule_volume() {
    let create =
        |top_radius, bottom_radius| TaperedCapsuleShapeSettings::new(1.5, top_radius, bottom_radius, None).create();

    // With equal radii, the volume should equal that of a capsule
    let tapered_capsule = create(2.0, 2.000_000_2).unwrap(); // Avoid automatic conversion to capsule
    assert_eq!(tapered_capsule.get_sub_type(), EShapeSubType::TaperedCapsule);
    let capsule = Shape::from(CapsuleShape::new(1.5, 2.0, None).unwrap());
    assert_eq!(capsule.get_sub_type(), EShapeSubType::Capsule);
    assert_approx!(tapered_capsule.get_volume(), capsule.get_volume(), 1.0e-4);

    // Swapping top and bottom radius should not change the volume
    let tapered_capsule = create(1.0, 2.0).unwrap();
    let v1 = tapered_capsule.get_volume();
    let v2 = create(2.0, 1.0).unwrap().get_volume();
    assert_approx!(v1, v2, 1.0e-4);

    // The volume should be between the volume of the two spheres plus the cone between their centers and the volume of the
    // bounding box
    let lower_bound = 4.0 / 3.0 * JPH_PI * (cubed(1.0) + cubed(2.0)) / 2.0
        + JPH_PI / 3.0 * 3.0 * (square(1.0) + 1.0 * 2.0 + square(2.0));
    assert!(v1 > lower_bound);
    assert!(v1 < tapered_capsule.get_local_bounds().get_volume());
}
