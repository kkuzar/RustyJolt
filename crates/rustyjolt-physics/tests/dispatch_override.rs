// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `CollisionDispatch::set_global`. This needs its own process, because the tables are global.

#[path = "common/test_shape.rs"]
mod test_shape;

use rustyjolt_math::*;
use rustyjolt_physics::EShapeSubType::{Sphere, User1, User2};
use rustyjolt_physics::*;
use std::cell::RefCell;
use test_shape::TestShape;

/// Gives two hits with the values that it got.
fn collide(
    shape1: &Shape,
    shape2: &Shape,
    scale1: Vec3,
    scale2: Vec3,
    center_of_mass_transform1: &Mat44,
    center_of_mass_transform2: &Mat44,
    id1: SubShapeIDCreator,
    id2: SubShapeIDCreator,
    _: &CollideShapeSettings,
    collector: &mut CollideShapeCollector,
    _: ShapeFilterArg,
) {
    assert_eq!((shape1.get_sub_type(), shape2.get_sub_type()), (User1, User2));
    for depth in [1.0, 2.0] {
        if collector.should_early_out() {
            return;
        }
        let mut hit = CollideShapeResult::new(
            center_of_mass_transform1.get_translation(),
            center_of_mass_transform2.get_translation(),
            scale1 + 10.0 * scale2,
            depth,
            id1.get_id(),
            id2.get_id(),
            TransformedShape::get_body_id(collector.get_context()),
        );
        hit.shape1_face.push(scale1);
        collector.add_hit(&hit);
    }
}

fn cast(
    shape_cast: &ShapeCast,
    _: &ShapeCastSettings,
    shape: &Shape,
    scale: Vec3,
    _: ShapeFilterArg,
    center_of_mass_transform2: &Mat44,
    id1: SubShapeIDCreator,
    id2: SubShapeIDCreator,
    collector: &mut CastShapeCollector,
) {
    assert_eq!((shape_cast.shape.get_sub_type(), shape.get_sub_type()), (User1, User2));
    assert_eq!((shape_cast.scale, scale), (Vec3::replicate(1.0), Vec3::replicate(2.0)));
    for fraction in [0.5, 0.25] {
        if collector.should_early_out() {
            return;
        }
        collector.add_hit(&ShapeCastResult::new(
            fraction,
            *center_of_mass_transform2 * shape_cast.center_of_mass_start.get_translation(),
            center_of_mass_transform2.get_translation(),
            center_of_mass_transform2.multiply_3x3(shape_cast.direction),
            true,
            id1.get_id(),
            id2.get_id(),
            TransformedShape::get_body_id(collector.get_context()),
        ));
    }
}

struct Order(RefCell<Vec<(EShapeSubType, EShapeSubType, BodyID)>>);

impl ShapeFilter for Order {
    fn should_collide_pair(&self, shape1: &Shape, _: SubShapeID, shape2: &Shape, _: SubShapeID, body: BodyID) -> bool {
        self.0.borrow_mut().push((shape1.get_sub_type(), shape2.get_sub_type(), body));
        true
    }
}

/// `User1` has scale 1 and `User2` scale 2.
fn scale(sub_type: EShapeSubType) -> Vec3 {
    Vec3::replicate(if sub_type == User1 { 1.0 } else { 2.0 })
}

/// One test, because the tables can be set once.
#[test]
#[cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))]
fn functions_of_the_application() {
    let mut dispatch = CollisionDispatch::default();
    // The last function counts
    dispatch.register_collide_shape(User1, User2, |_, _, _, _, _, _, _, _, _, _, _| panic!());
    dispatch.register_cast_shape(User1, User2, |_, _, _, _, _, _, _, _, _| panic!());
    dispatch.register_collide_shape(User1, User2, collide);
    dispatch.register_cast_shape(User1, User2, cast);
    dispatch.register_collide_shape(User2, User1, CollisionDispatch::reversed_collide_shape);
    dispatch.register_cast_shape(User2, User1, CollisionDispatch::reversed_cast_shape);
    // Also for the shapes of the crate
    dispatch.register_collide_shape(Sphere, Sphere, |_, _, _, _, _, _, _, _, _, _, _| {});
    assert!(dispatch.set_global().is_ok());

    let (position1, position2, direction) =
        (Vec3::new(1.0, 2.0, 3.0), Vec3::new(8.0, 4.0, 2.0), Vec3::new(4.0, 0.0, 8.0));
    let transform1 = RMat44::rotation_translation(Quat::rotation(Vec3::axis_y(), 0.5 * JPH_PI), position1.into());
    let body = BodyID::new(3);
    let id2 = SubShapeIDCreator::default().push_id(1, 1);
    for (type1, type2) in [(User1, User2), (User2, User1)] {
        let is_reversed = type1 == User2;
        let shape1 = TestShape::with_type(type1);
        let shape2 = Some(TestShape::with_type(type2));
        let mut target = TransformedShape::new(position2.into(), Quat::identity(), shape2, body, id2);
        target.set_shape_scale(scale(type2));
        let order = Order(RefCell::default());
        let filter = ShapeFilterArg::new(&order);
        let calls = if is_reversed { 2 } else { 1 };

        let mut all = AllHitCollisionCollector::default();
        let mut closest = ClosestHitCollisionCollector::default();
        let mut any = AnyHitCollisionCollector::default();
        let collectors: [&mut CollideShapeCollector; 3] = [&mut all, &mut closest, &mut any];
        for collector in collectors {
            let settings = CollideShapeSettings::default();
            target.collide_shape(&shape1, scale(type1), transform1, &settings, RVec3::zero(), collector, filter);
        }
        assert_eq!(order.0.take(), vec![(type1, type2, body); 3 * calls]);
        // A collector that wants one hit gets one, and `closest` asserts that the fraction only becomes lower
        assert_eq!(all.hits.len(), 2);
        assert_eq!(closest.get_early_out_fraction(), -2.0);
        assert_eq!(closest.hit.unwrap().penetration_depth, 2.0);
        assert_eq!(any.hit.unwrap().penetration_depth, 1.0);
        for hit in &all.hits {
            assert_eq!((hit.contact_point_on1, hit.contact_point_on2), (position1, position2));
            assert_eq!(hit.penetration_axis, Vec3::replicate(if is_reversed { -21.0 } else { 21.0 }));
            assert_eq!((hit.sub_shape_id1, hit.sub_shape_id2), (SubShapeID::default(), id2.get_id()));
            assert_eq!(hit.body_id2, body);
            assert_eq!([hit.shape1_face.len(), hit.shape2_face.len()], if is_reversed { [0, 1] } else { [1, 0] });
        }

        let mut all = AllHitCollisionCollector::default();
        let mut closest = ClosestHitCollisionCollector::default();
        let mut any = AnyHitCollisionCollector::default();
        let collectors: [&mut CastShapeCollector; 3] = [&mut all, &mut closest, &mut any];
        for collector in collectors {
            let shape_cast = RShapeCast::new(&shape1, scale(type1), transform1, direction);
            target.cast_shape(&shape_cast, &ShapeCastSettings::default(), RVec3::zero(), collector, filter);
        }
        assert_eq!(order.0.take(), vec![(type1, type2, body); 3 * calls]);
        assert_eq!(all.hits.len(), 2);
        assert_eq!(closest.get_early_out_fraction(), 0.25);
        assert_eq!(any.hit.unwrap().fraction, 0.5);
        for hit in &all.hits {
            // The reversed function sees shape 2 move, so its points are moved to where the shapes meet
            let moved = if is_reversed { hit.fraction * direction } else { Vec3::zero() };
            assert!(hit.base.contact_point_on1.is_close(position1 + moved, 1.0e-10));
            assert!(hit.base.contact_point_on2.is_close(position2 + moved, 1.0e-10));
            assert!(hit.base.penetration_axis.is_close(direction, 1.0e-10));
            assert_eq!((hit.base.sub_shape_id1, hit.base.sub_shape_id2), (SubShapeID::default(), id2.get_id()));
            assert!(hit.base.body_id2 == body && hit.is_back_face_hit);
        }
    }

    let sphere = Shape::from(SphereShape::new(1.0, None).unwrap());
    let target = TransformedShape { shape: Some(sphere.clone()), ..Default::default() };
    let mut hits = AllHitCollisionCollector::default();
    let (settings, filter) = (CollideShapeSettings::default(), ShapeFilterArg::default());
    target.collide_shape(&sphere, Vec3::one(), RMat44::identity(), &settings, RVec3::zero(), &mut hits, filter);
    assert!(!hits.had_hit());

    // Too late: queries have used the tables
    assert!(CollisionDispatch::default().set_global().is_err());
}
