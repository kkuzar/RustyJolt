// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use rustyjolt_math::{Mat44, Vec3, std_max};
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;

// CPP: ShapeTests::TestConvexHullShape
#[test]
fn convex_hull_shape() {
    const DENSITY: f32 = 1.5;

    // Create convex hull shape of a box
    let points = (0..8).map(|i| Vec3::new([5.0, 10.0][i >> 2], [6.0, 12.0][i >> 1 & 1], [7.0, 14.0][i & 1])).collect();
    let mut settings = ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None);
    settings.base.density = DENSITY;
    let shape = settings.create().unwrap();

    // Validate calculated center of mass
    assert_approx!(Vec3::new(7.5, 9.0, 10.5), shape.get_center_of_mass(), 1.0e-5);

    // Calculate reference value of mass and inertia of a box
    let mut reference = MassProperties::default();
    reference.set_mass_and_inertia_of_solid_box(Vec3::new(5.0, 6.0, 7.0), DENSITY);

    // Mass is easy to calculate, double check if set_mass_and_inertia_of_solid_box calculated it correctly
    assert_approx!(5.0 * 6.0 * 7.0 * DENSITY, reference.mass, 1.0e-6);

    // Get calculated inertia tensor
    let m = shape.get_mass_properties();
    assert_approx!(reference.mass, m.mass, 1.0e-6);
    assert!(reference.inertia.is_close(m.inertia, 1.0e-4 * 1.0e-4));

    // Check inner radius
    assert_approx!(shape.get_inner_radius(), 2.5);
}

// CPP: ShapeTests::TestConvexHullShapeSupportingFace
#[test]
fn convex_hull_shape_supporting_face() {
    let mut random = Random::default();
    for _ in 0..10 {
        // Hulls of random point clouds have sharp edges next to small faces
        let points: Vec<_> = (0..40)
            .map(|_| {
                let [x, y, z] = [0.15, 0.05, 0.075].map(|size| size * random.range(-1.0, 1.0));
                Vec3::new(x, y, z)
            })
            .collect();
        let mut shape_settings = ConvexHullShapeSettings::new(points.clone(), DEFAULT_CONVEX_RADIUS, None);
        // Hull should closely match the points, otherwise we can't use the original points to check the supporting face
        shape_settings.hull_tolerance = 1.0e-5;
        let shape = shape_settings.create().unwrap();
        let center = shape.get_center_of_mass();

        for _ in 0..100 {
            let [x, y, z] = [(); 3].map(|()| random.range(-1.0, 1.0));
            let direction = Vec3::new(x, y, z).normalized_or(Vec3::axis_y());
            let mut face = Face::default();
            shape.get_supporting_face(SubShapeID::default(), direction, Vec3::one(), Mat44::identity(), &mut face);

            // The face should reach as far as the hull does
            let hull_max = points.iter().fold(-f32::MAX, |max, &v| std_max(max, -(v - center).dot(direction)));
            let face_max = face.iter().fold(-f32::MAX, |max, &v| std_max(max, -v.dot(direction)));
            assert_approx!(face_max, hull_max, 1.0e-4);
        }
    }
}

/// Without a cached result. C++ tests a shape on the stack.
// CPP: ShapeTests::TestEmbeddedShape
#[test]
fn embedded_shape() {
    // Test a shape where construction succeeds
    let points = vec![Vec3::zero(), Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z()];
    let settings = ConvexHullShapeSettings { points, ..Default::default() };
    let shape = Shape::from(ConvexHullShape::from_settings(&settings).unwrap());

    // Test collide_point for this shape
    let mut collector = AllHitCollisionCollector::default();
    let mut collide_point = |v| {
        let point = Vec3::replicate(v) - shape.get_center_of_mass();
        shape.collide_point(point, SubShapeIDCreator::default(), &mut collector, ShapeFilterArg::default());
        collector.hits.len()
    };
    assert_eq!(collide_point(-0.1), 0);
    assert_eq!(collide_point(0.1), 1);

    // Test a shape where construction fails
    assert!(ConvexHullShape::from_settings(&ConvexHullShapeSettings::default()).is_err());
}
