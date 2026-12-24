// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The dispatch tables with the built-in functions, the shape filter, and the functions that all shapes share.

#[path = "common/test_shape.rs"]
mod test_shape;

use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::panic::catch_unwind;
use std::sync::Arc;
use test_shape::TestShape;

/// Records its calls and gives the same answer to all.
struct Filter {
    answer: bool,
    calls: RefCell<Vec<(Option<EShapeSubType>, EShapeSubType, BodyID)>>,
}

impl Filter {
    fn new(answer: bool) -> Self {
        Self { answer, calls: RefCell::default() }
    }
}

impl ShapeFilter for Filter {
    fn should_collide(&self, shape2: &Shape, _: SubShapeID, body_id2: BodyID) -> bool {
        self.calls.borrow_mut().push((None, shape2.get_sub_type(), body_id2));
        self.answer
    }

    fn should_collide_pair(
        &self,
        shape1: &Shape,
        _: SubShapeID,
        shape2: &Shape,
        _: SubShapeID,
        body_id2: BodyID,
    ) -> bool {
        self.calls.borrow_mut().push((Some(shape1.get_sub_type()), shape2.get_sub_type(), body_id2));
        self.answer
    }
}

fn sphere() -> Shape {
    SphereShape::new(1.0, None).unwrap().into()
}

fn cube() -> Shape {
    BoxShape::new(Vec3::one(), 0.0, None).unwrap().into()
}

fn place(shape: Shape) -> TransformedShape {
    let id = SubShapeIDCreator::default().push_id(1, 1);
    TransformedShape::new(RVec3::zero(), Quat::identity(), Some(shape), BodyID::new(3), id)
}

#[test]
fn the_filter_decides_and_gets_the_original_order() {
    use EShapeSubType::{Box as Cube, Sphere};
    for answer in [true, false] {
        let filter = Filter::new(answer);
        let arg = ShapeFilterArg::new(&filter);
        let (sphere, target, body) = (sphere(), place(cube()), BodyID::new(3));

        let mut hits = AllHitCollisionCollector::default();
        let settings = CollideShapeSettings::default();
        let (scale, start) = (Vec3::one(), RMat44::identity());
        target.collide_shape(&sphere, scale, start, &settings, RVec3::zero(), &mut hits, arg);
        assert_eq!(hits.had_hit(), answer);

        let mut hits = AllHitCollisionCollector::default();
        let cast = RShapeCast::new(&sphere, scale, start, Vec3::axis_x());
        target.cast_shape(&cast, &ShapeCastSettings::default(), RVec3::zero(), &mut hits, arg);
        assert_eq!(hits.had_hit(), answer);

        let mut hits = AllHitCollisionCollector::default();
        let ray = RRayCast { origin: RVec3::zero(), direction: Vec3::axis_x() };
        target.cast_ray_all(&ray, &RayCastSettings::default(), &mut hits, arg);
        assert_eq!(hits.had_hit(), answer);

        let mut hits = AllHitCollisionCollector::default();
        target.collide_point(RVec3::zero(), &mut hits, arg);
        assert_eq!(hits.had_hit(), answer);

        // This one does not set the body, as in C++
        let mut hits = AllHitCollisionCollector::default();
        target.collect_transformed_shapes(&AABox::biggest(), &mut hits, arg);
        assert_eq!(hits.had_hit(), answer);
        assert!(hits.hits.iter().all(|hit| hit.body_id == body));

        let pair = (Some(Sphere), Cube, body);
        let single = (None, Cube, body);
        assert_eq!(*filter.calls.borrow(), [pair, pair, single, single, (None, Cube, BodyID::INVALID)]);

        filter.calls.borrow_mut().clear();
        let id = SubShapeID::default();
        for (arg, first, second) in [(arg.reversed(), Cube, Sphere), (arg.reversed().reversed(), Sphere, Cube)] {
            assert_eq!(arg.should_collide_pair(&sphere, id, &cube(), id), answer);
            assert_eq!(filter.calls.borrow_mut().pop(), Some((Some(first), second, BodyID::INVALID)));
        }
    }
    let (id, all) = (SubShapeID::default(), ShapeFilterArg::default());
    assert!(all.should_collide(&sphere(), id) && all.should_collide_pair(&sphere(), id, &cube(), id));
}

#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn a_pair_without_a_function_asserts_and_has_no_hit() {
    let user = || TestShape::with_type(EShapeSubType::User1);
    let target = || place(sphere());
    let collide = catch_unwind(|| {
        let mut hits = AllHitCollisionCollector::default();
        let (settings, filter) = (CollideShapeSettings::default(), ShapeFilterArg::default());
        target().collide_shape(&user(), Vec3::one(), RMat44::identity(), &settings, RVec3::zero(), &mut hits, filter);
        assert!(!hits.had_hit());
    });
    let cast = catch_unwind(|| {
        let mut hits = AllHitCollisionCollector::default();
        let user = user();
        let cast = RShapeCast::new(&user, Vec3::one(), RMat44::identity(), Vec3::axis_x());
        let (settings, filter) = (ShapeCastSettings::default(), ShapeFilterArg::default());
        target().cast_shape(&cast, &settings, RVec3::zero(), &mut hits, filter);
        assert!(!hits.had_hit());
    });
    assert_eq!([collide.is_err(), cast.is_err()], [cfg!(debug_assertions); 2]);
}

#[test]
fn nothing_panics_without_a_shape() {
    let mut s = TransformedShape { body_id: BodyID::new(3), ..Default::default() };
    s.sub_shape_id_creator = s.sub_shape_id_creator.push_id(1, 2);
    let (zero, filter, sphere) = (RVec3::zero(), ShapeFilterArg::default(), sphere());

    let mut hit = RayCastResult::default();
    let ray = RRayCast { origin: zero, direction: Vec3::axis_x() };
    assert!(!s.cast_ray(&ray, &mut hit));
    assert_eq!(hit, RayCastResult::default());
    let mut rays = AllHitCollisionCollector::default();
    s.cast_ray_all(&ray, &RayCastSettings::default(), &mut rays, filter);
    let mut points = AllHitCollisionCollector::default();
    s.collide_point(zero, &mut points, filter);
    let mut collisions = AllHitCollisionCollector::default();
    let (scale, start) = (Vec3::one(), RMat44::identity());
    s.collide_shape(&sphere, scale, start, &CollideShapeSettings::default(), zero, &mut collisions, filter);
    let mut casts = AllHitCollisionCollector::default();
    let cast = RShapeCast::new(&sphere, scale, start, Vec3::axis_x());
    s.cast_shape(&cast, &ShapeCastSettings::default(), zero, &mut casts, filter);
    let mut shapes = AllHitCollisionCollector::default();
    s.collect_transformed_shapes(&AABox::biggest(), &mut shapes, filter);
    assert!(!rays.had_hit() && !points.had_hit() && !collisions.had_hit() && !casts.had_hit() && !shapes.had_hit());
    // As in C++, the collector keeps the context that it had
    assert!(rays.get_context().is_none() && collisions.get_context().is_none());

    let mut vertices = [Float3::default(); 3 * Shape::GET_TRIANGLES_MIN_TRIANGLES_REQUESTED];
    let mut triangles = s.get_triangles_start(&AABox::biggest(), zero);
    let count = triangles.get_triangles_next(Shape::GET_TRIANGLES_MIN_TRIANGLES_REQUESTED, &mut vertices, None);
    assert_eq!(count, 0);

    // An ID that does not start with the path of the shape
    let id = SubShapeID::from_value(0);
    let mut face = Face::default();
    s.get_supporting_face(id, Vec3::axis_x(), zero, &mut face);
    assert!(face.is_empty());
    assert_eq!(s.get_world_space_surface_normal(id, zero), Vec3::zero());
    assert!(Arc::ptr_eq(&s.get_material(id), default_physics_material()));
    assert_eq!(s.get_sub_shape_user_data(id), 0);
    let (child, remainder) = s.get_sub_shape_transformed_shape(id);
    assert!(child.shape.is_none() && child.body_id.is_invalid() && remainder.is_empty());
    assert_eq!(s.get_world_space_bounds(), AABox::default());

    let position = RVec3::new(1.0, 2.0, 3.0);
    s.set_world_transform(position, Quat::identity(), Vec3::replicate(2.0));
    let world = s.get_world_transform();
    assert_eq!(world.get_translation(), position);
    s.set_world_transform_matrix(world);
    assert_eq!((s.shape_position_com, s.get_shape_scale()), (position, Vec3::replicate(2.0)));
}

#[test]
fn a_custom_shape_needs_a_type_for_the_application() {
    for sub_type in EShapeSubType::ALL {
        let shape = Shape::custom(Arc::new(TestShape { sub_type, ..Default::default() }));
        assert_eq!(shape.is_ok(), sub_type.name().starts_with("User"), "{sub_type:?}");
        assert!(shape.is_ok_and(|shape| shape.get_sub_type() == sub_type) || !sub_type.name().starts_with("User"));
    }
}

#[test]
fn default_functions_of_a_shape() {
    let shape = TestShape { base: ShapeBase::new(9), ..Default::default() }.shape();
    let id = SubShapeID::from_value(5);
    let (leaf, remainder) = shape.get_leaf_shape(id).unwrap();
    assert!(leaf.ptr_eq(&shape) && remainder == id);
    assert_eq!((shape.get_sub_shape_user_data(id), shape.must_be_static(), shape.get_depth()), (9, false, 1));
    assert!(shape.get_support_function(ESupportMode::Default, &mut SupportBuffer::default(), Vec3::one()).is_none());

    let mut hits = AllHitCollisionCollector::default();
    let rotation = Quat::rotation(Vec3::axis_y(), 0.5 * JPH_PI);
    let transform = Mat44::rotation_translation(rotation, Vec3::new(1.0, 2.0, 3.0));
    shape.transform_shape(transform.pre_scaled(Vec3::new(2.0, 1.0, -3.0)), &mut hits);
    let hit = &hits.hits[0];
    assert!(hit.shape.as_ref().unwrap().ptr_eq(&shape) && hit.body_id.is_invalid());
    assert_eq!(hit.shape_position_com, RVec3::new(1.0, 2.0, 3.0));
    let result = Mat44::rotation(hit.shape_rotation).pre_scaled(hit.get_shape_scale());
    assert!(result.is_close(transform.pre_scaled(Vec3::new(2.0, 1.0, -3.0)).get_rotation(), 1.0e-10));

    // A sphere cannot have this scale
    let (sphere, scale) = (sphere(), Vec3::new(2.0, 1.0, 1.0));
    sphere.transform_shape(Mat44::scale(scale), &mut hits);
    assert!(!sphere.is_valid_scale(scale));
    assert_eq!(hits.hits[1].get_shape_scale(), sphere.make_scale_valid(scale));

    // The user data belongs to all clones
    shape.set_user_data(10);
    assert_eq!(leaf.get_user_data(), 10);
}

#[test]
fn a_shape_in_use_cannot_be_restored() {
    let mut shape = TestShape::default().shape();
    shape.restore_sub_shape_state(&[Some(sphere()), None]).unwrap();
    shape.restore_material_state(&[None]).unwrap();
    assert!(shape.restore_material_state(&[]).is_err());
    let clone = shape.clone();
    assert!(shape.restore_sub_shape_state(&[]).is_err() && shape.restore_material_state(&[None]).is_err());
    drop(clone);
    shape.restore_sub_shape_state(&[]).unwrap();

    // Spheres and boxes have a material and no children
    for mut shape in [sphere(), cube()] {
        shape.restore_material_state(&[None]).unwrap();
        shape.restore_sub_shape_state(&[]).unwrap();
        assert!(shape.restore_sub_shape_state(&[None]).is_err() && shape.restore_material_state(&[]).is_err());
    }
}

#[test]
fn stats_count_the_memory_of_a_shared_shape_once() {
    let child = TestShape::default().shape();
    let children = vec![Some(child.clone()), None, Some(child.clone())];
    let parent = TestShape { children, ..Default::default() }.shape();
    let mut visited = BTreeMap::new();
    assert_eq!(parent.get_stats_recursive(&mut visited), Stats { size_bytes: 20, num_triangles: 3 });
    assert_eq!(child.get_stats_recursive(&mut visited), Stats { size_bytes: 0, num_triangles: 1 });
}

#[test]
fn a_point_is_inside_with_an_odd_number_of_hits() {
    for (num_hits, point, expected) in [
        (0, Vec3::zero(), None),
        (1, Vec3::zero(), Some(SubShapeID::default())),
        (2, Vec3::zero(), None),
        (3, Vec3::zero(), Some(SubShapeIDCreator::default().push_id(2, 4).get_id())),
        (1, Vec3::new(0.0, 1.5, 0.0), None),
    ] {
        let test = Arc::new(TestShape { num_hits, ..Default::default() });
        let shape = Shape::custom(test.clone()).unwrap();
        let mut hits = AllHitCollisionCollector::default();
        hits.set_context(Some(&TransformedShape { body_id: BodyID::new(3), ..Default::default() }));
        let id = SubShapeIDCreator::default();
        collide_point_using_ray_cast(&shape, point, id, &mut hits, ShapeFilterArg::default());
        let expected = expected.map(|sub_shape_id2| CollidePointResult { body_id: BodyID::new(3), sub_shape_id2 });
        assert_eq!(hits.hits, Vec::from_iter(expected));
        let is_in_bounds = point == Vec3::zero();
        assert_eq!(test.log.lock().unwrap().is_empty(), !is_in_bounds);
        if is_in_bounds {
            assert_eq!(test.log.lock().unwrap()[3..], [0.0, 1.1 * 2.0, 0.0]);
        }
    }
}

#[test]
fn a_soft_body_vertex_keeps_the_largest_penetration() {
    let mut vertex = CollideSoftBodyVertex { largest_penetration: -f32::MAX, ..Default::default() };
    assert!(vertex.update_penetration(-1.0) && !vertex.update_penetration(-1.0) && !vertex.update_penetration(-2.0));
    assert!(vertex.update_penetration(0.5));
    vertex.set_collision(Plane::new(Vec3::axis_y(), 2.0), 4);
    assert_eq!((vertex.largest_penetration, vertex.colliding_shape_index), (0.5, 4));
    assert_eq!(vertex.collision_plane.get_normal(), Vec3::axis_y());
}

#[test]
fn collectors_keep_the_context_without_the_shape() {
    fn check<R: CollisionResult + Clone, T: CollisionCollectorTraits>() {
        let mut all = AllHitCollisionCollector::<R, T>::default();
        let mut closest = ClosestHitCollisionCollector::<R, T>::default();
        let mut per_body = ClosestHitPerBodyCollisionCollector::<R, T>::default();
        let mut any = AnyHitCollisionCollector::<R, T>::default();
        let collectors: [&mut dyn CollisionCollector<R, T>; 4] = [&mut all, &mut closest, &mut per_body, &mut any];
        for collector in collectors {
            assert!(TransformedShape::get_body_id(collector.get_context()).is_invalid());
            let shape = TransformedShape { shape: Some(sphere()), body_id: BodyID::new(5), ..Default::default() };
            collector.set_context(Some(&shape));
            assert!(collector.get_context().unwrap().shape.is_none());
            assert_eq!(TransformedShape::get_body_id(collector.get_context()), BodyID::new(5));
            collector.set_context(None);
            assert!(collector.get_context().is_none());
        }
    }
    check::<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
    check::<ShapeCastResult, CollisionCollectorTraitsCastShape>();
}
