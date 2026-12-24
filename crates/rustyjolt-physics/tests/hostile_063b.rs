// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Edits, settings and saved bytes of mutable compound shapes that are wrong, and the cases that C++ does not survive.

use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::Random;
use std::io::Result;

fn cube() -> Shape {
    BoxShape::new(Vec3::new(1.0, 2.0, 3.0), 0.05, None).unwrap().into()
}

/// `n` children at x = 0, 4, 8...
fn row(n: u8) -> Shape {
    let mut settings = MutableCompoundShapeSettings::default();
    for i in 0..n {
        settings.base.add_shape(4.0 * f32::from(i) * Vec3::axis_x(), Quat::identity(), cube(), i.into());
    }
    settings.create().unwrap()
}

fn mutable(shape: &Shape) -> &MutableCompoundShape {
    shape.as_mutable_compound().unwrap()
}

fn add(shape: &Shape, child: &Shape) -> std::result::Result<usize, ShapeError> {
    mutable(shape).add_shape(Vec3::zero(), Quat::identity(), child.clone(), 0, usize::MAX)
}

fn save(shape: &Shape) -> Vec<u8> {
    let mut data = Vec::new();
    shape.save_with_children(&mut data, &mut ShapeToIDMap::new(), &mut MaterialToIDMap::new()).unwrap();
    data
}

fn restore(mut data: &[u8]) -> Result<Option<Shape>> {
    Shape::restore_with_children(&mut StreamIn::without_factory(&mut data), &mut Vec::new(), &mut Vec::new())
}

#[test]
fn cycles_are_errors() {
    let [a, b, c] = [row(2), row(2), row(1)];
    assert!(add(&a, &a).is_err());
    add(&a, &b).unwrap();
    assert!(add(&b, &a).is_err());
    add(&b, &c).unwrap();
    assert!(add(&c, &a).is_err());
    // Also through other shapes, and by a replacement
    let decorated = RotatedTranslatedShape::new(Vec3::zero(), Quat::identity(), a.clone()).unwrap().into();
    assert!(add(&c, &decorated).is_err());
    let compound = mutable(&c);
    assert!(compound.modify_shape(0, Vec3::zero(), Quat::identity(), Some(a.clone())).is_err());
    let transforms = [(Vec3::zero(), Quat::identity())];
    assert!(compound.modify_shapes(0, &transforms, Some(std::slice::from_ref(&b))).is_err());
    assert_eq!(compound.get_sub_shapes().len(), 1);
    // A clone of a shape is another shape
    add(&c, &Shape::from(mutable(&a).clone_shape())).unwrap_or_default();
}

/// The check for a cycle and the edit are one step, for `add_shape` and `modify_shape`.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn two_threads_cannot_make_a_cycle() {
    for _ in 0..200 {
        // Many children make the check take some time
        let [a, b] = [row(200), row(200)];
        let start = std::sync::Barrier::new(2);
        let ok = std::thread::scope(|s| {
            let other = s.spawn(|| {
                start.wait();
                mutable(&b).modify_shape(0, Vec3::zero(), Quat::identity(), Some(a.clone())).is_ok()
            });
            start.wait();
            [add(&a, &b).is_ok(), other.join().unwrap()]
        });
        assert_eq!(ok.iter().filter(|&&ok| ok).count(), 1);
    }
}

/// Wrong edits change nothing.
#[test]
fn wrong_edits_are_errors() {
    let shape = row(5);
    let compound = mutable(&shape);
    let before = save(&shape);
    let (zero, one) = (Vec3::zero(), Quat::identity());
    let not_normalized = Quat::new(0.0, 0.0, 0.0, 2.0);
    for position in [Vec3::replicate(f32::NAN), Vec3::replicate(f32::INFINITY), Vec3::replicate(1.0e30)] {
        assert!(compound.add_shape(position, one, cube(), 0, 0).is_err());
        assert!(compound.modify_shape(1, position, one, None).is_err());
    }
    assert!(compound.add_shape(zero, not_normalized, cube(), 0, 0).is_err());
    assert!(compound.modify_shape(0, zero, not_normalized, Some(cube())).is_err());
    assert!(compound.modify_shape(5, zero, one, None).is_err());
    assert!(compound.modify_shapes(6, &[], None).is_err());
    assert!(compound.modify_shapes(4, &[(zero, one); 2], None).is_err());
    assert!(compound.modify_shapes(usize::MAX, &[(zero, one)], None).is_err());
    assert!(compound.modify_shapes(0, &[(zero, one); 2], Some(&[cube()])).is_err());
    assert!(compound.remove_shape(5).is_err());
    assert!(compound.set_compound_user_data(5, 1).is_err());
    assert!(compound.get_sub_shape(5).is_none());
    // An empty compound needs all bits of a path
    let empty = row(0);
    assert!(add(&shape, &empty).is_err());
    assert!(compound.modify_shape(0, zero, one, Some(empty.clone())).is_err());
    assert!(compound.modify_shapes(0, &[(zero, one)], Some(&[cube(), cube()])).is_err());
    assert_eq!(save(&shape), before);
    add(&empty, &empty.as_mutable_compound().unwrap().clone_shape().into()).unwrap();

    // Also without a change at the end
    compound.modify_shapes(5, &[], None).unwrap();
    assert_eq!(save(&shape), before);

    let mut settings = MutableCompoundShapeSettings::default();
    settings.base.add_shape(zero, not_normalized, cube(), 0);
    assert!(settings.create().is_err());
}

#[test]
fn shapes_in_shapes_have_a_limit() {
    let mut shape = row(1);
    let mut error = None;
    for _ in 0..200 {
        let outer = row(0);
        error = add(&outer, &shape).err();
        if error.is_some() {
            break;
        }
        shape = outer;
    }
    assert!(error.is_some());
    assert_eq!(shape.get_depth(), 100);
    assert!(restore(&save(&shape)).is_ok());
}

/// A child that was edited after it was added can need more bits of a path than there are. It can still be removed, as
/// in C++, but nothing can be added.
#[test]
fn a_removal_cannot_fail_because_of_the_bits() {
    let [outer, a, b] = [row(0), row(1), row(1)];
    for child in [&a, &b, &cube()] {
        add(&outer, child).unwrap();
    }
    mutable(&a).remove_shape(0).unwrap();
    mutable(&b).remove_shape(0).unwrap();
    add(&a, &row(0)).unwrap();
    add(&b, &row(0)).unwrap();
    // A restore would refuse it
    assert!(refused(&outer));
    assert!(add(&outer, &cube()).is_err());
    assert_eq!(mutable(&outer).get_sub_shapes().len(), 3);
    for left in [2, 1, 0] {
        mutable(&outer).remove_shape(0).unwrap();
        assert_eq!(mutable(&outer).get_sub_shapes().len(), left);
    }
}

/// Adds `count` mutable compounds one in another, from the outside in. Returns the outermost and the innermost one.
fn outside_in(count: usize) -> (Shape, Shape) {
    let root = row(0);
    let mut inner = root.clone();
    for _ in 0..count {
        let next = row(0);
        add(&inner, &next).unwrap();
        inner = next;
    }
    (root, inner)
}

fn refused(shape: &Shape) -> bool {
    shape.save_with_children(&mut Vec::new(), &mut ShapeToIDMap::new(), &mut MaterialToIDMap::new()).is_err()
}

fn decorated(shape: &Shape) -> Shape {
    RotatedTranslatedShape::new(Vec3::zero(), Quat::identity(), shape.clone()).unwrap().into()
}

/// What is saved can be restored.
#[test]
fn a_save_of_a_too_deep_shape_is_an_error() {
    let (root, _) = outside_in(99);
    restore(&save(&root)).unwrap().unwrap();
    assert!(refused(&outside_in(100).0));
    let (mut shape, _) = outside_in(20_000);
    assert!(refused(&shape));
    // A drop of the whole chain recurses once for each level, as in C++: free it from the outermost shape
    while let Some(child) = mutable(&shape).get_sub_shape(0) {
        shape = child.get_shape().clone();
    }

    // Decorators count too
    let (root, mut inner) = outside_in(0);
    for _ in 0..98 {
        let next = row(0);
        add(&inner, &decorated(&next)).unwrap();
        inner = next;
    }
    assert!(refused(&root));

    // A shared shape that is deeper at its second place: 1 + 50 + 60 levels
    let mut first = row(1);
    for _ in 1..60 {
        let next = row(0);
        add(&next, &first).unwrap();
        first = next;
    }
    let second = row(1);
    let outer = row(0);
    add(&outer, &first).unwrap();
    add(&outer, &second).unwrap();
    // It grows after it was added. The only child of each is replaced, so that the paths stay short
    let replace = |shape: &Shape, child: &Shape| {
        mutable(shape).modify_shape(0, Vec3::zero(), Quat::identity(), Some(child.clone())).unwrap();
    };
    let mut last = second;
    for _ in 1..50 {
        let next = row(1);
        replace(&last, &next);
        last = next;
    }
    restore(&save(&outer)).unwrap().unwrap();
    replace(&last, &first);
    assert!(refused(&outer));
    // Also when it was saved before
    let (mut shapes, mut materials) = (ShapeToIDMap::new(), MaterialToIDMap::new());
    first.save_with_children(&mut Vec::new(), &mut shapes, &mut materials).unwrap();
    assert!(outer.save_with_children(&mut Vec::new(), &mut shapes, &mut materials).is_err());
}

/// C++ accepts this: the depth is never more than 2.
#[test]
fn two_shapes_can_take_turns_as_parent() {
    let (a, b) = (row(1), row(1));
    for turn in 0..200 {
        let (parent, child) = if turn % 2 == 0 { (&a, &b) } else { (&b, &a) };
        add(parent, child).unwrap();
        mutable(parent).remove_shape(1).unwrap();
    }
}

/// 40 shapes that each have the next 2 as children: the ways to the last one are too many to visit each.
#[test]
fn children_shared_at_different_depths_take_no_extra_time() {
    let shapes: Vec<Shape> = (0..40).map(|_| row(1)).collect();
    for i in 0..38 {
        add(&shapes[i], &shapes[i + 1]).unwrap();
        add(&shapes[i], &shapes[i + 2]).unwrap();
    }
    // The wrong position stops the edit after the test for cycles. An accepted one calculates bounds along each way, as
    // in C++
    let nan = Vec3::replicate(f32::NAN);
    assert!(mutable(&row(0)).add_shape(nan, Quat::identity(), shapes[0].clone(), 0, 0).is_err());
    assert!(add(&shapes[39], &shapes[0]).is_err());
}

/// The bytes of a mutable compound and its children are of one moment.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn a_save_during_edits_can_be_restored() {
    let (shape, outer) = (row(2), row(0));
    add(&outer, &shape).unwrap();
    let sphere: Shape = SphereShape::new(1.0, None).unwrap().into();
    let stop = std::sync::atomic::AtomicBool::new(false);
    std::thread::scope(|s| {
        s.spawn(|| {
            let (compound, one) = (mutable(&shape), Quat::identity());
            while !stop.load(std::sync::atomic::Ordering::Relaxed) {
                compound.modify_shape(0, 10.0 * Vec3::axis_x(), one, Some(sphere.clone())).unwrap();
                add(&shape, &cube()).unwrap();
                compound.remove_shape(2).unwrap();
                compound.modify_shape(0, Vec3::zero(), one, Some(cube())).unwrap();
            }
        });
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            for _ in 0..3000 {
                let restored = restore(&save(&outer)).unwrap().unwrap();
                let children = mutable(&innermost_of(&restored)).get_sub_shapes();
                let is_sphere = children[0].get_shape().get_sub_type() == EShapeSubType::Sphere;
                assert_eq!(children[0].get_position_com().get_x() > 0.0, is_sphere);
            }
        }));
        stop.store(true, std::sync::atomic::Ordering::Relaxed);
        result.unwrap();
    });
}

/// The only child.
fn innermost_of(outer: &Shape) -> Shape {
    mutable(outer).get_sub_shape(0).unwrap().get_shape().clone()
}

/// C++ asserts in a debug build. The last child of each block of 4 that has a hit wins, as in its release build.
#[test]
fn any_hit_can_get_more_than_one_hit() {
    let shape = row(0);
    for _ in 0..5 {
        add(&shape, &cube()).unwrap();
    }
    let mut any = AnyHitCollisionCollector::default();
    shape.collide_point(Vec3::zero(), SubShapeIDCreator::default(), &mut any, ShapeFilterArg::default());
    let last = mutable(&shape).get_sub_shape_id_from_index(4, SubShapeIDCreator::default()).get_id();
    assert_eq!(any.hit.unwrap().sub_shape_id2, last);
}

#[test]
fn children_without_mass_keep_the_center_of_mass() {
    let shape = row(0);
    mutable(&shape).adjust_center_of_mass().unwrap();
    add(&shape, &row(0)).unwrap();
    mutable(&shape).adjust_center_of_mass().unwrap();
    assert_eq!(shape.get_center_of_mass(), Vec3::zero());
}

#[test]
fn modify_shapes_checks_each_position_around_the_center_of_mass() {
    let shape = row(0);
    let compound = mutable(&shape);
    let far = 1.5e19 * Vec3::axis_x();
    compound.add_shape(far, Quat::identity(), cube(), 0, 0).unwrap();
    compound.add_shape(far, Quat::identity(), cube(), 0, 0).unwrap();
    compound.adjust_center_of_mass().unwrap();
    let before = save(&shape);
    // The position is fine, its distance to the center of mass is not
    for wrong in [-far, Vec3::replicate(f32::NAN)] {
        assert!(compound.modify_shapes(0, &[(far, Quat::identity()), (wrong, Quat::identity())], None).is_err());
        assert_eq!(save(&shape), before);
    }
}

#[test]
fn settings_with_bounds_that_are_not_finite_are_an_error() {
    let plane = PlaneShape::new(Plane::new(Vec3::axis_y(), 0.0), None, 2.0e38).unwrap();
    let mut settings = MutableCompoundShapeSettings::default();
    settings.base.add_shape(Vec3::zero(), Quat::identity(), Shape::from(plane), 0);
    assert_eq!(settings.create().unwrap_err().to_string(), "The compound is not finite");
}

/// Shared shapes without a volume count too.
#[test]
fn there_can_be_too_many_empty_leaves() {
    let mut shape = row(0);
    let empty = EmptyShapeSettings::default().create().unwrap();
    for _ in 0..100 {
        add(&shape, &empty).unwrap();
    }
    for _ in 0..2 {
        let outer = row(0);
        for _ in 0..100 {
            add(&outer, &shape).unwrap();
        }
        shape = outer;
    }
    let outer = row(0);
    assert_eq!((0..100).take_while(|_| add(&outer, &shape).is_ok()).count(), (1 << 24) / 1_000_000);
}

/// Shared children count as many times as they are used.
#[test]
fn there_can_be_too_many_leaves() {
    let mut shape = row(100);
    for _ in 0..2 {
        let outer = row(0);
        for _ in 0..100 {
            add(&outer, &shape).unwrap();
        }
        shape = outer;
    }
    let outer = row(0);
    let added = (0..100).take_while(|_| add(&outer, &shape).is_ok()).count();
    assert_eq!(added, (1 << 24) / 1_000_000);
}

#[test]
fn a_center_of_mass_too_far_from_a_child_is_an_error() {
    let shape = row(0);
    let compound = mutable(&shape);
    let small: Shape = BoxShape::new(Vec3::replicate(0.1), 0.0, None).unwrap().into();
    for (x, child) in [(1.5e19, cube()), (-1.5e19, small)] {
        compound.add_shape(x * Vec3::axis_x(), Quat::identity(), child, 0, usize::MAX).unwrap();
    }
    let before = save(&shape);
    assert!(compound.adjust_center_of_mass().is_err());
    assert_eq!(save(&shape), before);
}

/// A collector that edits the shape, which a query holds no lock for.
struct Editor<'a> {
    shape: &'a Shape,
    num_hits: usize,
}

impl CollisionCollector<CollidePointResult, CollisionCollectorTraitsCollidePoint> for Editor<'_> {
    fn get_early_out_fraction(&self) -> f32 {
        f32::MAX
    }

    fn reset_early_out_fraction(&mut self, _: f32) {}

    fn set_context(&mut self, _: Option<&TransformedShape>) {}

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    fn add_hit(&mut self, _: &CollidePointResult) {
        self.num_hits += 1;
        mutable(self.shape).remove_shape(0).unwrap();
    }
}

#[test]
fn a_collector_can_edit_the_shape() {
    let shape = row(0);
    for _ in 0..6 {
        add(&shape, &cube()).unwrap();
    }
    let mut editor = Editor { shape: &shape, num_hits: 0 };
    shape.collide_point(Vec3::zero(), SubShapeIDCreator::default(), &mut editor, ShapeFilterArg::default());
    // The query sees the children that were there at the start
    assert_eq!(editor.num_hits, 6);
    assert!(mutable(&shape).get_sub_shapes().is_empty());
}

/// C++ writes behind the end of the buffer.
#[test]
fn a_full_buffer_ends_the_search() {
    let shape = row(9);
    let compound = mutable(&shape);
    for length in 0..11 {
        let mut indices = vec![u32::MAX; length];
        let count = compound.get_intersecting_sub_shapes(&AABox::biggest(), &mut indices);
        assert_eq!(count, length.min(9));
        assert!(indices[..count].iter().copied().eq(0..count as u32));
    }
}

#[test]
fn old_paths_give_nothing() {
    // One too high, with the same number of bits
    let shape = row(7);
    let compound = mutable(&shape);
    let id = compound.get_sub_shape_id_from_index(6, SubShapeIDCreator::default()).get_id();
    compound.remove_shape(6).unwrap();
    assert!(compound.get_sub_shape_index_from_id(id).is_none());
    assert!(shape.get_leaf_shape(id).is_none());

    let shape = row(3);
    let compound = mutable(&shape);
    let last = compound.get_sub_shape_id_from_index(2, SubShapeIDCreator::default()).get_id();
    compound.remove_shape(2).unwrap();
    compound.remove_shape(1).unwrap();
    compound.remove_shape(0).unwrap();
    for id in [last, SubShapeID::default()] {
        assert!(compound.get_sub_shape_index_from_id(id).is_none());
        assert!(shape.get_leaf_shape(id).is_none());
        assert_eq!(shape.get_surface_normal(id, Vec3::zero()), Vec3::zero());
        assert_eq!(shape.get_sub_shape_user_data(id), 0);
        shape.get_material(id);
    }
}

fn is_inexact(shape: &Shape) -> bool {
    let is_inexact = |s: &SubShape| !s.get_rotation().is_normalized(1.0e-5);
    shape.as_mutable_compound().is_some_and(|c| c.get_sub_shapes().iter().any(is_inexact))
}

/// Saved data with any byte changed or cut off is an error or a shape that can be queried and edited.
#[test]
fn damaged_data() {
    let good = save(&row(6));
    assert!(restore(&good).is_ok());
    for length in 0..good.len() {
        assert!(restore(&good[..length]).is_err());
    }
    let mut random = Random::new(1);
    for _ in 0..5000 {
        let mut data = good.clone();
        for _ in 0..1 + random.bits() % 3 {
            let at = random.bits() as usize % data.len();
            data[at] = [0, 0x7f, 0x80, 0xff, random.bits() as u8][random.bits() as usize % 5];
        }
        let Ok(Some(shape)) = restore(&data) else { continue };
        // As in C++, a debug build asserts when it uses a rotation that is not normalized
        if cfg!(debug_assertions) && is_inexact(&shape) {
            continue;
        }
        let mut hits = AllHitCollisionCollector::default();
        shape.collide_point(Vec3::zero(), SubShapeIDCreator::default(), &mut hits, ShapeFilterArg::default());
        let mut hit = RayCastResult::default();
        shape.cast_ray(&RayCast { origin: Vec3::zero(), direction: Vec3::axis_x() }, Default::default(), &mut hit);
        if let Some(compound) = shape.as_mutable_compound() {
            // An edit of damaged values is an error or has no effect on safety
            compound.adjust_center_of_mass().unwrap_or_default();
            compound.remove_shape(0).unwrap_or_default();
            add(&shape, &cube()).unwrap_or_default();
        }
    }
}

/// As C++, a restore takes each bound, because an edit can make ones that are not finite.
#[test]
fn a_shape_with_bounds_that_are_not_finite_can_be_restored() {
    let large: Shape = BoxShape::new(Vec3::replicate(3.0e38), 0.0, None).unwrap().into();
    let shape = row(0);
    let turn = Quat::rotation(Vec3::axis_z(), 0.7);
    mutable(&shape).add_shape(Vec3::zero(), turn, large.clone(), 0, 0).unwrap();
    let mut data = Vec::new();
    shape.save_binary_state(&mut data).unwrap();
    let mut restored = Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut &data[..])).unwrap();
    restored.restore_sub_shape_state(&[Some(large)]).unwrap();
    assert_eq!(save(&restored), save(&shape));
}

/// The size is that of the values, without nodes.
#[test]
fn stats_count_the_values() {
    let size = |n| row(n).get_stats().size_bytes;
    assert_eq!(size(0), size_of::<MutableCompoundShape>());
    let block = size(1) - size(0);
    assert_eq!(size(5) - size(4), block);
    assert!(size(4) > size(3) && size(4) - size(3) < block);
}

#[test]
fn a_child_that_is_not_rotated_is_scaled_under_water() {
    let mut settings = StaticCompoundShapeSettings::default();
    for x in [-4.0, 4.0] {
        settings.base.add_shape(x * Vec3::axis_x(), Quat::identity(), cube(), 0);
    }
    let water = Plane::new(Vec3::axis_y(), -100.0);
    for shape in [settings.create().unwrap(), row(2)] {
        let volume = shape.get_submerged_volume(Mat44::identity(), Vec3::new(2.0, 3.0, 4.0), &water);
        // 2 boxes of 2 x 4 x 6, scaled by 24
        for v in [volume.total_volume, volume.submerged_volume] {
            assert!((v - 2304.0).abs() < 0.1, "{v}");
        }
    }
}
