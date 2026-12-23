// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::contact_listener_tests::logging_contact_listener::EType;
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_geometry::{Plane, Support};
use rustyjolt_math::{JPH_PI, Mat44, Quat, RVec3, Vec3, cos, degrees_to_radians, sin, std_max};
use rustyjolt_physics::scale_helpers::MIN_SCALE;
use rustyjolt_physics::*;

// CPP: ShapeTests::TestCapsuleVsConvexHullInertia
#[test]
fn capsule_vs_convex_hull_inertia() {
    let (half_height, radius) = (5.0, 3.0);

    // Create a capsule
    let mut capsule = CapsuleShape::new(half_height, radius, None).unwrap();
    capsule.base.density = 7.0;
    let density = capsule.base.density;
    let capsule = Shape::from(capsule);
    let mp_capsule = capsule.get_mass_properties();

    // Verify mass
    let mass_cylinder = 2.0 * half_height * JPH_PI * (radius * radius) * density;
    let mass_sphere = 4.0 / 3.0 * JPH_PI * (radius * radius * radius) * density;
    assert_approx!(mp_capsule.mass, mass_cylinder + mass_sphere);

    // Extract support points
    let mut buffer = SupportBuffer::default();
    let support = capsule.get_support_function(ESupportMode::IncludeConvexRadius, &mut buffer, Vec3::one()).unwrap();
    let capsule_points: Vec<Vec3> = Vec3::unit_sphere().iter().map(|&v| support.get_support(v)).collect();

    // Create a convex hull using the support points
    let mut capsule_hull = ConvexHullShapeSettings::new(capsule_points, DEFAULT_CONVEX_RADIUS, None);
    capsule_hull.base.density = density;
    let mp_capsule_hull = capsule_hull.create().unwrap().get_mass_properties();

    // The mass and inertia of the hull are a bit smaller, since the hull is an approximation
    let mass_error = (mp_capsule_hull.mass - mp_capsule.mass) / mp_capsule.mass;
    assert!(mass_error > -0.05);
    assert!(mass_error < 0.0);
    for i in 0..3 {
        for j in 0..3 {
            if i == j {
                let inertia_error =
                    (mp_capsule_hull.inertia[(i, j)] - mp_capsule.inertia[(i, j)]) / mp_capsule.inertia[(i, j)];
                assert!(inertia_error > -0.05);
                assert!(inertia_error < 0.0);
            } else {
                assert_eq!(mp_capsule.inertia[(i, j)], 0.0);
                let scaled_inertia = mp_capsule_hull.inertia[(i, j)] / mp_capsule_hull.mass;
                assert_approx!(scaled_inertia, 0.0, 1.0e-3);
            }
        }
    }
}

// CPP: ShapeTests::TestTriangleShapeConvexRadius
#[test]
fn triangle_shape_convex_radius() {
    const RADIUS: f32 = 0.03;
    let up = Vec3::axis_y();

    // Triangle in the XZ plane
    let [v1, v2, v3] = [Vec3::new(-1.0, 0.0, -1.0), Vec3::new(1.0, 0.0, -1.0), Vec3::new(0.0, 0.0, 1.0)];
    let triangle = TriangleShapeSettings::new(v1, v2, v3, RADIUS, None).create().unwrap();
    assert_eq!(triangle.get_local_bounds().max.get_y(), RADIUS);

    for scale in [1.0_f32, 2.0, -2.0] {
        let scale3 = Vec3::replicate(scale);
        let scaled_radius = scale.abs() * RADIUS;
        let mut buffer = SupportBuffer::default();

        // Including the convex radius: the support point has the radius and the convex radius is 0
        let support = triangle.get_support_function(ESupportMode::IncludeConvexRadius, &mut buffer, scale3).unwrap();
        assert_eq!(support.get_convex_radius(), 0.0);
        assert_approx!(support.get_support(up).dot(up), scaled_radius);

        // Excluding the convex radius: the support point does not have it and it is given separately
        let support = triangle.get_support_function(ESupportMode::ExcludeConvexRadius, &mut buffer, scale3).unwrap();
        assert_approx!(support.get_convex_radius(), scaled_radius);
        assert_approx!(support.get_support(up).dot(up), 0.0);

        // Default: support point + convex radius match the shape
        let support = triangle.get_support_function(ESupportMode::Default, &mut buffer, scale3).unwrap();
        assert_approx!(support.get_support(up).dot(up) + support.get_convex_radius(), scaled_radius);
    }

    // Collide against a horizontal plane at height `plane_y` (solid below)
    let collide_vs_plane = |plane_y: f32| {
        let plane = PlaneShape::new(Plane::new(Vec3::axis_y(), -plane_y), None, PlaneShape::DEFAULT_HALF_EXTENT);
        let mut collector = ClosestHitCollisionCollector::<CollideShapeResult, _>::default();
        CollisionDispatch::collide_shape_vs_shape(
            &triangle,
            &plane.unwrap().into(),
            Vec3::one(),
            Vec3::one(),
            &Mat44::identity(),
            &Mat44::identity(),
            SubShapeIDCreator::default(),
            SubShapeIDCreator::default(),
            &CollideShapeSettings::default(),
            &mut collector,
            ShapeFilterArg::default(),
        );
        collector.hit
    };

    // The plane is 0.03 below the inflated triangle, no collision
    assert!(collide_vs_plane(-0.06).is_none());

    // The plane is 0.01 above the lowest point of the inflated triangle
    let hit = collide_vs_plane(-0.02).unwrap();
    assert_approx!(hit.penetration_depth, 0.01);
    assert_approx!(hit.contact_point_on1.get_y(), -RADIUS);
    assert_approx!(hit.contact_point_on2.get_y(), -0.02);
}

// CPP: ShapeTests::TestCapsuleShapeSupportingFace
#[test]
fn capsule_shape_supporting_face() {
    const RADIUS: f32 = 0.1;

    // A regular capsule and a capsule with a cylinder that is shorter than cCapsuleProjectionSlop
    for half_height in [0.3, 0.005] {
        let shape = Shape::from(CapsuleShape::new(half_height, RADIUS, None).unwrap());

        // From a direction along the axis of the capsule to a direction perpendicular to it
        for angle in (0..=90).step_by(5) {
            let a = degrees_to_radians(angle as f32);
            let direction = Vec3::new(sin(a), cos(a), 0.0);
            let mut face = Face::default();
            shape.get_supporting_face(SubShapeID::default(), direction, Vec3::one(), Mat44::identity(), &mut face);

            // Along the axis there is only 1 point so no face, perpendicular to it the face is the side of the cylinder
            if angle == 0 {
                assert!(face.is_empty());
            } else if angle == 90 {
                assert_eq!(face.len(), 2);
            }

            // If there is a face, it reaches as far as the capsule does
            if !face.is_empty() {
                let capsule_max = half_height * direction.get_y().abs() + RADIUS;
                let face_max = face.iter().map(|v| -v.dot(direction)).fold(-f32::MAX, std_max);
                assert_approx!(face_max, capsule_max, 1.0e-5);
            }
        }
    }
}

/// A capsule that goes into the floor: its contact points are as deep as it is, and the penetration is resolved until the
/// penetration slop.
fn capsule_penetrating_floor(half_height: f32, radius: f32, angle: f32, floor_is_plane: bool) {
    const PENETRATION: f32 = 0.08;

    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let listener = c.listen();

    // A floor with its surface at Y = 0
    let floor = if floor_is_plane {
        let plane = PlaneShape::new(Plane::new(Vec3::axis_y(), 0.0), None, PlaneShape::DEFAULT_HALF_EXTENT).unwrap();
        let (position, rotation) = (RVec3::zero(), Quat::identity());
        let settings = BodyCreationSettings::new(plane, position, rotation, EMotionType::Static, layers::NON_MOVING);
        c.create_body(&settings, EActivation::DontActivate)
    } else {
        c.create_floor()
    };

    // A capsule with its axis at `angle` from the floor normal and its lowest point below the floor. It cannot rotate, so
    // that it keeps this angle.
    let center_to_lowest_point = half_height * cos(angle) + radius;
    let mut settings = BodyCreationSettings::new(
        CapsuleShape::new(half_height, radius, None).unwrap(),
        RVec3::from(Vec3::new(0.0, center_to_lowest_point - PENETRATION, 0.0)),
        Quat::rotation(Vec3::axis_z(), angle),
        EMotionType::Dynamic,
        layers::MOVING,
    );
    settings.allowed_dofs =
        EAllowedDOFs(EAllowedDOFs::TRANSLATION_X.0 | EAllowedDOFs::TRANSLATION_Y.0 | EAllowedDOFs::TRANSLATION_Z.0);
    let capsule = c.create_body(&settings, EActivation::Activate);
    assert!(floor < capsule);

    // Simulate a step and check the contact that was added
    c.simulate_single_step();
    let log = listener.take();
    let entry =
        log.iter().find(|e| e.kind == EType::Add && [e.body1, e.body2] == [floor, capsule]).expect("no contact");
    let manifold = entry.manifold.as_ref().unwrap();
    // The normal moves body 2 (the capsule) out of the collision
    assert_approx!(manifold.world_space_normal, Vec3::axis_y(), 1.0e-5);
    assert_approx!(manifold.penetration_depth, PENETRATION, 1.0e-5);

    // The deepest contact point is as deep as the penetration depth
    let points = manifold.relative_contact_points_on1.iter().zip(manifold.relative_contact_points_on2.iter());
    let max_penetration =
        points.map(|(on1, on2)| (*on1 - *on2).dot(manifold.world_space_normal)).fold(-f32::MAX, std_max);
    assert_approx!(max_penetration, PENETRATION, 1.0e-5);

    c.simulate(1.0, || ());
    let lowest_point = c.system.get_body_interface().get_position(capsule).get_y() as f32 - center_to_lowest_point;
    assert_approx!(lowest_point, -c.system.get_physics_settings().penetration_slop, 1.0e-3);
}

// CPP: ShapeTests::TestCapsuleShapePenetratingFloor
#[test]
fn capsule_shape_penetrating_floor() {
    for floor_is_plane in [false, true] {
        // From resting on its end to lying on its side
        for angle in [10.0, 45.0, 90.0] {
            // A capsule with a cylinder that is shorter than cCapsuleProjectionSlop, and a regular one
            capsule_penetrating_floor(0.005, 0.1, degrees_to_radians(angle), floor_is_plane);
            capsule_penetrating_floor(0.3, 0.1, degrees_to_radians(angle), floor_is_plane);
        }
    }
}

/// `IsValidScale` is `valid` for the first scales and not for the others. A scale of zero is never valid.
fn check_scales(shape: &Shape, valid: &[[f32; 3]], invalid: &[[f32; 3]]) {
    assert!(!shape.is_valid_scale(Vec3::zero()));
    for (scales, expected) in [(valid, true), (invalid, false)] {
        for &[x, y, z] in scales {
            assert_eq!(shape.is_valid_scale(Vec3::new(x, y, z)), expected, "{x} {y} {z}");
        }
    }
}

/// `MakeScaleValid` gives exactly the second scale for the first.
fn check_made_valid(shape: &Shape, cases: &[[[f32; 3]; 2]]) {
    for &[from, to] in cases {
        let [from, to] = [from, to].map(|[x, y, z]| Vec3::new(x, y, z));
        assert_eq!(shape.make_scale_valid(from), to, "{from:?}");
    }
}

/// `MakeScaleValid` of zero is [`MIN_SCALE`].
fn check_zero_made_valid(shape: &Shape) {
    // Averaging can cause a slight error
    let tolerance = (1.0e-6 * MIN_SCALE) * (1.0e-6 * MIN_SCALE);
    assert!(shape.make_scale_valid(Vec3::zero()).is_close(Vec3::replicate(MIN_SCALE), tolerance));
}

type Children = Vec<(Vec3, Quat, Shape)>;

fn static_compound(children: &Children) -> Shape {
    let mut settings = StaticCompoundShapeSettings::default();
    children.iter().for_each(|(p, r, s)| settings.base.add_shape(*p, *r, s.clone(), 0));
    settings.create().unwrap()
}

fn mutable_compound(children: &Children) -> Shape {
    let mut settings = MutableCompoundShapeSettings::default();
    children.iter().for_each(|(p, r, s)| settings.base.add_shape(*p, *r, s.clone(), 0));
    settings.create().unwrap()
}

// CPP: ShapeTests::TestIsValidScale
#[test]
fn is_valid_scale() {
    let v = Vec3::new;
    let uniform = [[2.0, 2.0, 2.0], [-1.0, 1.0, -1.0]];
    let one_and_two = [[1.0, 1.0, 1.0], [2.0, 2.0, 2.0]];
    let not_uniform = [[2.0, 1.0, 1.0], [1.0, 2.0, 1.0], [1.0, 1.0, 2.0]];
    let any = [[1.0, 1.0, 1.0], [2.0, 2.0, 2.0], [2.0, 1.0, 1.0], [1.0, 2.0, 1.0], [1.0, 1.0, 2.0]];
    let flat = [[0.0, 1.0, 0.0], [1.0, 0.0, 1.0]];
    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    // Simple shapes
    let sphere: Shape = SphereShape::new(2.0, None).unwrap().into();
    check_scales(&sphere, &uniform, &not_uniform);
    check_zero_made_valid(&sphere);
    check_made_valid(&sphere, &[[[-2.0, 3.0, 4.0], [-3.0, 3.0, 3.0]]]);

    let capsule: Shape = CapsuleShape::new(2.0, 0.5, None).unwrap().into();
    check_scales(&capsule, &uniform, &[&flat[..], &not_uniform].concat());
    check_zero_made_valid(&capsule);
    check_made_valid(&capsule, &[[[-2.0, 3.0, 4.0], [-3.0, 3.0, 3.0]]]);

    let tapered_capsule = TaperedCapsuleShapeSettings::new(2.0, 0.5, 0.7, None).create().unwrap();
    check_scales(&tapered_capsule, &uniform, &not_uniform);
    check_zero_made_valid(&tapered_capsule);
    check_made_valid(&tapered_capsule, &[[[2.0, -3.0, 4.0], [3.0, -3.0, 3.0]]]);

    // Cylinders: Y can differ from X and Z
    let cylinder: Shape = CylinderShape::new(0.5, 2.0, DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    let tapered = TaperedCylinderShapeSettings::new(0.5, 2.0, 3.0, DEFAULT_CONVEX_RADIUS, None).create().unwrap();
    for shape in [cylinder, tapered] {
        let valid = [[2.0, 2.0, 2.0], [-1.0, 1.0, -1.0], [1.0, 2.0, 1.0]];
        check_scales(&shape, &valid, &[flat[0], flat[1], [2.0, 1.0, 1.0], [1.0, 1.0, 2.0]]);
        check_zero_made_valid(&shape);
        check_made_valid(
            &shape,
            &[[[-1.0e-10, 1.0, 1.0e-10], [-MIN_SCALE, 1.0, MIN_SCALE]], [[2.0, 5.0, -4.0], [3.0, 5.0, -3.0]]],
        );
    }

    let [t1, t2, t3] = [v(1.0, 2.0, 3.0), v(4.0, 5.0, 6.0), v(7.0, 8.0, 9.0)];
    let triangle: Shape = TriangleShape::new(t1, t2, t3, 0.0, None).unwrap().into();
    check_scales(&triangle, &[&uniform[..], &not_uniform].concat(), &axes);
    check_zero_made_valid(&triangle);
    check_made_valid(&triangle, &[[[2.0, 5.0, -4.0], [2.0, 5.0, -4.0]]]);

    // With a convex radius
    let triangle2: Shape = TriangleShape::new(t1, t2, t3, 0.01, None).unwrap().into();
    check_scales(&triangle2, &uniform, &[&axes[..], &not_uniform].concat());
    check_zero_made_valid(&triangle2);
    check_made_valid(&triangle2, &[[[2.0, 6.0, -4.0], [4.0, 4.0, -4.0]]]);

    // Scaled shapes
    let scaled: Shape = ScaledShape::new(sphere.clone(), v(1.0, 2.0, 1.0)).unwrap().into();
    let invalid = [[1.0, 1.0, 1.0], [2.0, 1.0, 1.0], [1.0, 2.0, 1.0], [1.0, 1.0, 2.0]];
    check_scales(&scaled, &[[1.0, 0.5, 1.0], [-1.0, 0.5, 1.0]], &invalid);
    check_made_valid(&scaled, &[[[3.0, 3.0, 3.0], [4.0, 2.0, 4.0]], [[4.0, 2.0, 4.0], [4.0, 2.0, 4.0]]]);
    let scaled2: Shape = ScaledShape::new(scaled, v(1.0, 0.5, 1.0)).unwrap().into();
    check_scales(&scaled2, &uniform, &not_uniform);
    check_made_valid(&scaled2, &[[[3.0, 3.0, 3.0], [3.0, 3.0, 3.0]], [[5.0, 2.0, 5.0], [4.0, 4.0, 4.0]]]);

    let scaled_triangle: Shape = ScaledShape::new(triangle.clone(), v(10.0, 11.0, 12.0)).unwrap().into();
    let turn = |axis, angle: f32| Quat::rotation(axis, angle * JPH_PI);
    let (p1, p2, none) = (v(1.0, 2.0, 3.0), v(4.0, 5.0, 6.0), Quat::identity());
    // Around Z, so that only X and Y must be equal
    let sheared = [[2.0, 1.0, 1.0], [1.0, 2.0, 1.0]];
    let along_z = [[1.0, 1.0, 1.0], [2.0, 2.0, 2.0], [1.0, 1.0, 2.0]];
    let cylinder: Shape = CylinderShape::new(1.0, 0.5, DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    // A cylinder turned by 90 degrees around Z, so that Y and Z must be equal
    let turned = (p1, turn(Vec3::axis_z(), -0.5), cylinder);
    let check_turned = |shape: &Shape, averaged: Vec3| {
        for scale in [[2.0, 2.0, 2.0], [1.0, 2.0, 2.0], [1.0, 2.0, -2.0]] {
            let [x, y, z] = scale;
            assert!(shape.is_valid_scale(v(x, y, z)));
        }
        assert!(!shape.is_valid_scale(v(2.0, 1.0, 2.0)));
        assert!(!shape.is_valid_scale(v(2.0, 2.0, 1.0)));
        for scale in [Vec3::replicate(2.0), Vec3::replicate(-2.0), v(1.0, 2.0, 2.0), v(1.0, 2.0, -2.0)] {
            assert!(shape.make_scale_valid(scale).is_close(scale, 1.0e-12), "{scale:?}");
        }
        for scale in [v(2.0, 1.0, 2.0), v(2.0, 2.0, 1.0)] {
            assert!(shape.make_scale_valid(scale).is_close(averaged, 1.0e-12), "{scale:?}");
        }
    };

    // Compounds
    for compound in [static_compound as fn(&Children) -> Shape, mutable_compound] {
        // Shapes that can only be scaled uniformly
        let shape = compound(&vec![
            (p1, turn(Vec3::axis_x(), 0.1), sphere.clone()),
            (p2, turn(Vec3::axis_y(), 0.1), capsule.clone()),
        ]);
        check_scales(&shape, &one_and_two, &not_uniform);

        // Triangles can be scaled in any way, also after turns of 90 degrees
        for rotations in [[none, none], [turn(Vec3::axis_z(), -0.5), turn(Vec3::axis_z(), 0.5)]] {
            let shape =
                compound(&vec![(p1, rotations[0], triangle.clone()), (p2, rotations[1], scaled_triangle.clone())]);
            check_scales(&shape, &any, &[]);
        }

        // Other turns would shear, which a diagonal scale cannot express
        let shape = compound(&vec![
            (p1, turn(Vec3::axis_z(), 0.25), triangle.clone()),
            (p1, turn(Vec3::axis_z(), -0.25), triangle.clone()),
        ]);
        check_scales(&shape, &along_z, &sheared);
    }
    // Not the best solution, but there is no logic to average over YZ only
    check_turned(&mutable_compound(&vec![turned.clone()]), Vec3::replicate(5.0 / 3.0));

    // Rotated translated shapes
    let rotated = |position, rotation, inner: &Shape| -> Shape {
        RotatedTranslatedShapeSettings::new(position, rotation, inner.clone()).create().unwrap()
    };
    let shape = rotated(p1, turn(Vec3::axis_x(), 0.1), &sphere);
    check_scales(&shape, &one_and_two, &not_uniform);
    check_scales(&rotated(p2, none, &scaled_triangle), &any, &[]);
    check_scales(&rotated(p1, turn(Vec3::axis_z(), -0.5), &triangle), &any, &[]);
    check_scales(&rotated(p1, turn(Vec3::axis_z(), 0.25), &triangle), &along_z, &sheared);
    // Y and Z are averaged here
    check_turned(&rotated(turned.0, turned.1, &turned.2), v(2.0, 1.5, 1.5));
}

// CPP: ShapeTests::TestOutOfSubShapeIDBits
#[test]
fn out_of_sub_shape_id_bits() {
    const SAMPLES: u32 = 1024;
    const BITS_PER_COMPOUND: u32 = 4;

    let samples = vec![0.0; (SAMPLES * SAMPLES) as usize];
    let settings = HeightFieldShapeSettings::new(samples, Vec3::zero(), Vec3::one(), SAMPLES, Vec::new(), Vec::new());
    let mut previous_shape = settings.create().unwrap();

    // The bits for all triangles of the height field
    let mut num_bits = 32 - ((SAMPLES - 1) * (SAMPLES - 1) * 2).leading_zeros();

    loop {
        assert_eq!(previous_shape.get_sub_shape_id_bits_recursive(), num_bits);

        let mut compound_settings = StaticCompoundShapeSettings::default();
        for i in 0..1 << BITS_PER_COMPOUND {
            let position = Vec3::new(i as f32, 0.0, 0.0);
            compound_settings.base.add_shape(position, Quat::identity(), previous_shape.clone(), 0);
        }
        let result = compound_settings.create();
        num_bits += BITS_PER_COMPOUND;

        if num_bits < SubShapeID::MAX_BITS {
            previous_shape = result.unwrap();
        } else {
            // We ran out of bits
            assert!(result.is_err());
            break;
        }
    }
}
