// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Mat44, Quat, RMat44, RVec3, Vec3};
use rustyjolt_physics::*;

fn sphere(radius: f32) -> Shape {
    SphereShape::new(radius, None).unwrap().into()
}

fn cube(half_size: f32) -> Shape {
    BoxShape::new(Vec3::replicate(half_size), DEFAULT_CONVEX_RADIUS, None).unwrap().into()
}

fn bounds(min: [f32; 3], max: [f32; 3]) -> AABox {
    AABox::new(Vec3::new(min[0], min[1], min[2]), Vec3::new(max[0], max[1], max[2]))
}

fn points(
    shape: &Shape,
    point: Vec3,
    collector: &mut AllHitCollisionCollector<CollidePointResult, CollisionCollectorTraitsCollidePoint>,
) {
    let point = point - shape.get_center_of_mass();
    shape.collide_point(point, SubShapeIDCreator::default(), collector, ShapeFilterArg::default());
}

fn add(shape: &MutableCompoundShape, x: f32, child: &Shape, index: usize) {
    shape.add_shape(Vec3::new(x, 0.0, 0.0), Quat::identity(), child.clone(), 0, index).unwrap();
}

// CPP: MutableCompoundShapeTests::TestMutableCompoundShapeAddRemove
#[test]
fn mutable_compound_shape_add_remove() {
    let mut settings = MutableCompoundShapeSettings::default();
    let sphere1 = sphere(1.0);
    settings.base.add_shape(Vec3::zero(), Quat::identity(), sphere1.clone(), 0);
    let shape = settings.create().unwrap();
    let compound = shape.as_mutable_compound().unwrap();

    // The child that is hit at this position
    let hit = |position: Vec3| {
        let mut collector = AllHitCollisionCollector::default();
        points(&shape, position, &mut collector);
        assert!(collector.hits.len() <= 1);
        collector.hits.first().map(|hit| {
            let (index, _) = compound.get_sub_shape_index_from_id(hit.sub_shape_id2).unwrap();
            compound.get_sub_shape(index).unwrap().get_shape().clone()
        })
    };
    // The children, the bounds, and the child at x = 0, 10, 15 and 20
    let check = |children: &[&Shape], min: [f32; 3], max: [f32; 3], hits: &[(f32, Option<&Shape>)]| {
        let sub_shapes = compound.get_sub_shapes();
        assert_eq!(sub_shapes.len(), children.len());
        assert!(sub_shapes.iter().zip(children).all(|(s, child)| s.get_shape().ptr_eq(child)));
        assert_eq!(shape.get_local_bounds(), bounds(min, max));
        for &(x, child) in hits {
            let found = hit(Vec3::new(x, 0.0, 0.0));
            assert_eq!(found.map(|s| s.as_ptr()), child.map(Shape::as_ptr), "x = {x}");
        }
    };

    check(&[&sphere1], [-1.0, -1.0, -1.0], [1.0, 1.0, 1.0], &[(0.0, Some(&sphere1))]);

    let sphere2 = sphere(2.0);
    add(compound, 10.0, &sphere2, 0); // Insert at the start
    let hits = [(0.0, Some(&sphere1)), (10.0, Some(&sphere2))];
    check(&[&sphere2, &sphere1], [-1.0, -2.0, -2.0], [12.0, 2.0, 2.0], &hits);

    let sphere3 = sphere(3.0);
    add(compound, 20.0, &sphere3, 2); // Insert at the end
    let hits = [(0.0, Some(&sphere1)), (10.0, Some(&sphere2)), (20.0, Some(&sphere3))];
    check(&[&sphere2, &sphere1, &sphere3], [-1.0, -3.0, -3.0], [23.0, 3.0, 3.0], &hits);

    compound.remove_shape(1).unwrap();
    let hits = [(0.0, None), (10.0, Some(&sphere2)), (20.0, Some(&sphere3))];
    check(&[&sphere2, &sphere3], [8.0, -3.0, -3.0], [23.0, 3.0, 3.0], &hits);

    let sphere4 = sphere(4.0);
    add(compound, 0.0, &sphere4, usize::MAX); // Insert at the end
    let hits = [(0.0, Some(&sphere4)), (10.0, Some(&sphere2)), (20.0, Some(&sphere3))];
    check(&[&sphere2, &sphere3, &sphere4], [-4.0, -4.0, -4.0], [23.0, 4.0, 4.0], &hits);

    let sphere5 = sphere(1.0);
    add(compound, 15.0, &sphere5, 1); // Insert in the middle
    let hits = [(0.0, Some(&sphere4)), (10.0, Some(&sphere2)), (15.0, Some(&sphere5)), (20.0, Some(&sphere3))];
    check(&[&sphere2, &sphere5, &sphere3, &sphere4], [-4.0, -4.0, -4.0], [23.0, 4.0, 4.0], &hits);

    compound.remove_shape(3).unwrap();
    let hits = [(0.0, None), (10.0, Some(&sphere2)), (15.0, Some(&sphere5)), (20.0, Some(&sphere3))];
    check(&[&sphere2, &sphere5, &sphere3], [8.0, -3.0, -3.0], [23.0, 3.0, 3.0], &hits);

    compound.remove_shape(1).unwrap();
    let hits = [(0.0, None), (10.0, Some(&sphere2)), (15.0, None), (20.0, Some(&sphere3))];
    check(&[&sphere2, &sphere3], [8.0, -3.0, -3.0], [23.0, 3.0, 3.0], &hits);

    compound.remove_shape(1).unwrap();
    let hits = [(0.0, None), (10.0, Some(&sphere2)), (15.0, None), (20.0, None)];
    check(&[&sphere2], [8.0, -2.0, -2.0], [12.0, 2.0, 2.0], &hits);

    compound.remove_shape(0).unwrap();
    let hits = [(0.0, None), (10.0, None), (15.0, None), (20.0, None)];
    check(&[], [0.0; 3], [0.0; 3], &hits);
}

// CPP: MutableCompoundShapeTests::TestMutableCompoundShapeAdjustCenterOfMass
#[test]
fn mutable_compound_shape_adjust_center_of_mass() {
    // Start with a box at (-1 0 0)
    let mut settings = MutableCompoundShapeSettings::default();
    let box_shape1 = cube(1.0);
    box_shape1.set_user_data(1);
    settings.base.add_shape(Vec3::new(-1.0, 0.0, 0.0), Quat::identity(), box_shape1, 0);
    let shape = settings.create().unwrap();
    let compound = shape.as_mutable_compound().unwrap();
    assert_eq!(shape.get_center_of_mass(), Vec3::new(-1.0, 0.0, 0.0));
    assert_eq!(shape.get_local_bounds(), bounds([-1.0; 3], [1.0; 3]));

    // Check that we can hit the box with this user data
    let check_hit = |x: f32, user_data: u64| {
        let mut collector = AllHitCollisionCollector::default();
        points(&shape, Vec3::new(x, 0.0, 0.0), &mut collector);
        assert_eq!(collector.hits.len(), 1);
        assert_eq!(shape.get_sub_shape_user_data(collector.hits[0].sub_shape_id2), user_data);
    };
    check_hit(-0.5, 1);

    // Now add another box at (1 0 0)
    let box_shape2 = cube(1.0);
    box_shape2.set_user_data(2);
    add(compound, 1.0, &box_shape2, usize::MAX);
    assert_eq!(shape.get_center_of_mass(), Vec3::new(-1.0, 0.0, 0.0));
    assert_eq!(shape.get_local_bounds(), bounds([-1.0, -1.0, -1.0], [3.0, 1.0, 1.0]));

    // Check that we can hit both boxes
    check_hit(-0.5, 1);
    check_hit(0.5, 2);

    // Adjust the center of mass
    compound.adjust_center_of_mass().unwrap();
    assert_eq!(shape.get_center_of_mass(), Vec3::zero());
    assert_eq!(shape.get_local_bounds(), bounds([-2.0, -1.0, -1.0], [2.0, 1.0, 1.0]));

    // Check that we can hit both boxes
    check_hit(-0.5, 1);
    check_hit(0.5, 2);
}

// CPP: MutableCompoundShapeTests::TestEmptyMutableCompoundShape
#[test]
fn empty_mutable_compound_shape() {
    // Create an empty compound shape
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let shape = MutableCompoundShapeSettings::default().create().unwrap();
    let mut bcs =
        BodyCreationSettings::new(shape.clone(), RVec3::zero(), Quat::identity(), EMotionType::Dynamic, layers::MOVING);
    bcs.linear_damping = 0.0;
    bcs.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
    bcs.mass_properties_override.mass = 1.0;
    bcs.mass_properties_override.inertia = Mat44::identity();
    let body_id = c.system.get_body_interface().create_and_add_body(&bcs, EActivation::Activate).unwrap();

    // Simulate with empty shape
    c.simulate(1.0, || {});
    let expected_pos = c.predict_position(RVec3::zero(), Vec3::zero(), c.system.get_gravity(), 1.0);
    assert_approx!(c.system.get_body_interface().get_position(body_id), expected_pos);

    // Check that we can't hit the shape
    let box_shape = cube(10000.0);
    let mut collector = AllHitCollisionCollector::default();
    let collide = |collector: &mut AllHitCollisionCollector<_, _>| {
        c.system.get_narrow_phase_query().collide_shape(
            &box_shape,
            Vec3::one(),
            RMat44::identity(),
            &CollideShapeSettings::default(),
            RVec3::zero(),
            collector,
            &(),
            &(),
            &(),
            ShapeFilterArg::default(),
        );
    };
    collide(&mut collector);
    assert!(collector.hits.is_empty());

    // Add a box to the compound shape
    let com = shape.get_center_of_mass();
    add(shape.as_mutable_compound().unwrap(), 0.0, &cube(1.0), usize::MAX);
    c.system.get_body_interface().notify_shape_changed(body_id, com, false, EActivation::DontActivate).unwrap();

    // Check that we can now hit the shape
    collide(&mut collector);
    assert_eq!(collector.hits.len(), 1);
    assert_eq!(collector.hits[0].body_id2, body_id);
}
