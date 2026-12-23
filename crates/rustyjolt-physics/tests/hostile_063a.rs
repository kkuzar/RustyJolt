// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Settings, saved bytes and paths of static compound shapes that are wrong.

use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_geometry::{AABox, OrientedBox, Plane};
use rustyjolt_math::{JPH_PI, Mat44, Quat, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::Random;
use std::cell::Cell;
use std::collections::BTreeSet;
use std::io::{ErrorKind, Result};
use std::iter::successors;
use std::marker::PhantomData;
use std::sync::Arc;

fn restore(mut data: &[u8]) -> Result<Option<Shape>> {
    Shape::restore_with_children(&mut StreamIn::without_factory(&mut data), &mut Vec::new(), &mut Vec::new())
}

fn save(shape: &Shape) -> Vec<u8> {
    let mut data = Vec::new();
    shape.save_with_children(&mut data, &mut ShapeToIDMap::new(), &mut MaterialToIDMap::new()).unwrap();
    data
}

fn cube() -> Shape {
    BoxShape::new(Vec3::new(1.0, 2.0, 3.0), 0.05, None).unwrap().into()
}

fn empty() -> Shape {
    EmptyShape::new(Vec3::zero()).unwrap().into()
}

fn settings(children: impl IntoIterator<Item = (Vec3, Shape)>) -> StaticCompoundShapeSettings {
    let mut settings = StaticCompoundShapeSettings::default();
    for (n, (position, shape)) in children.into_iter().enumerate() {
        settings.base.add_shape(position, Quat::identity(), shape, n as u32);
    }
    settings
}

/// Shapes at x = 0, 4, 8...
fn row(shapes: impl IntoIterator<Item = Shape>) -> StaticCompoundShapeSettings {
    settings(shapes.into_iter().zip(0_u8..).map(|(shape, n)| (4.0 * f32::from(n) * Vec3::axis_x(), shape)))
}

fn as_compound(shape: &Shape) -> &StaticCompoundShape {
    let Shape::StaticCompound(compound) = shape else { panic!("not a compound") };
    compound
}

/// 6 children, so that the tree has 2 levels; one is a compound and one has a rotation.
fn nested() -> Shape {
    let inner = row([cube(), empty(), cube()]).create().unwrap();
    let mut settings = row([cube(), inner, empty(), cube(), cube()]);
    settings.base.add_shape(Vec3::axis_y(), Quat::rotation(Vec3::axis_z(), 1.0), cube(), 7);
    settings.create().unwrap()
}

/// All queries end without a panic, also with a path that does not exist.
fn query(shape: &Shape) {
    let (one, transform, id) = (Vec3::one(), Mat44::identity(), SubShapeIDCreator::default());
    let filter = ShapeFilterArg::default();
    let scale = shape.make_scale_valid(Vec3::new(1.0, 2.0, 1.0));
    shape.get_mass_properties();
    shape.get_volume();
    shape.get_world_space_bounds(transform, scale);
    shape.get_submerged_volume(transform, scale, &Plane::new(Vec3::axis_y(), 0.0));
    let mut leaves = AllHitCollisionCollector::default();
    let bounds = AABox::biggest();
    shape.collect_transformed_shapes(&bounds, Vec3::zero(), Quat::identity(), scale, id, &mut leaves, filter);
    let paths = leaves.hits.iter().map(|leaf| leaf.sub_shape_id_creator.get_id());
    for path in paths.chain([SubShapeID::default()]) {
        shape.get_leaf_shape(path);
        shape.get_material(path);
        shape.get_sub_shape_user_data(path);
        shape.get_surface_normal(path, one);
        shape.get_supporting_face(path, one, scale, transform, &mut Face::default());
        shape.get_sub_shape_transformed_shape(path, one, Quat::identity(), scale);
    }
    let ray = RayCast { origin: 5.0 * one, direction: -10.0 * one };
    shape.cast_ray(&ray, id, &mut RayCastResult::default());
    shape.cast_ray_all(&ray, &RayCastSettings::default(), id, &mut AllHitCollisionCollector::default(), filter);
    shape.collide_point(one, id, &mut AllHitCollisionCollector::default(), filter);
    shape.collide_soft_body_vertices(transform, scale, &mut [CollideSoftBodyVertex::default()], 0);
    shape.transform_shape(transform, &mut leaves);
    let (cube, unit) = (cube(), Vec3::one());
    for (s1, s2, scale1, scale2) in [(shape, &cube, scale, unit), (&cube, shape, unit, scale)] {
        CollisionDispatch::collide_shape_vs_shape(
            s1,
            s2,
            scale1,
            scale2,
            &transform,
            &transform,
            id,
            id,
            &CollideShapeSettings::default(),
            &mut AllHitCollisionCollector::default(),
            filter,
        );
        CollisionDispatch::cast_shape_vs_shape_local_space(
            &ShapeCast::new(s1, scale1, transform, one),
            &ShapeCastSettings::default(),
            s2,
            scale2,
            filter,
            &transform,
            id,
            id,
            &mut AllHitCollisionCollector::default(),
        );
    }
}

#[test]
fn a_file_that_ends_too_early_is_an_error() {
    let data = save(&nested());
    let restored = restore(&data).unwrap().unwrap();
    assert_eq!(save(&restored), data);
    query(&restored);
    for length in 0..data.len() {
        assert_eq!(restore(&data[..length]).unwrap_err().kind(), ErrorKind::UnexpectedEof, "{length}");
    }
}

/// As in C++, a debug build asserts when a query uses a rotation that is not normalized. A release build must not panic.
fn asserts(shape: &Shape) -> bool {
    let is_inexact = |rotation: Quat| !rotation.is_normalized(1.0e-5);
    cfg!(debug_assertions)
        && (match shape {
            Shape::RotatedTranslated(shape) => is_inexact(shape.get_rotation()),
            Shape::StaticCompound(shape) => shape.get_sub_shapes().iter().any(|s| is_inexact(s.get_rotation())),
            _ => false,
        } || shape.save_sub_shape_state().iter().flatten().any(asserts))
}

/// Wrong bytes give an error or another shape that works.
#[test]
fn wrong_bytes_do_not_panic() {
    let (mut random, original) = (Random::new(1), save(&nested()));
    let mut num_shapes = 0;
    let mut test = |change: &dyn Fn(&mut [u8])| {
        let mut data = original.clone();
        change(&mut data);
        if let Ok(Some(shape)) = restore(&data) {
            assert_eq!(save(&restore(&save(&shape)).unwrap().unwrap()), save(&shape));
            if !asserts(&shape) {
                query(&shape);
            }
            num_shapes += 1;
        }
    };
    for at in 0..original.len() {
        for value in 0..=255 {
            test(&|data| data[at] = value);
        }
    }
    for at in 0..original.len() - 3 {
        for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, f32::MAX, 1.0e30, 1.0e18, 1.0e-30, 0.0] {
            test(&|data| data[at..at + 4].copy_from_slice(&value.to_le_bytes()));
        }
    }
    for _ in 0..5_000 {
        let changes: [_; 4] = std::array::from_fn(|_| (random.bits() as usize % original.len(), random.bits() as u8));
        test(&|data| changes.iter().for_each(|&(at, value)| data[at] = value));
    }
    assert!(num_shapes > 10_000);
}

fn error(settings: &dyn ShapeSettings) -> String {
    settings.create().unwrap_err().to_string()
}

const NOT_FINITE: &str = "The compound is not finite";

#[test]
fn wrong_values_are_errors() {
    for bad in [f32::NAN, f32::INFINITY, 3.0e38] {
        let v = Vec3::new(1.0, bad, 1.0);
        assert_eq!(error(&settings([(v, cube()), (Vec3::zero(), cube())])), NOT_FINITE);
        // Without a mass, so that the center of mass is fine
        assert_eq!(error(&settings([(v, empty()), (Vec3::zero(), empty())])), NOT_FINITE);
    }
    let bad_rotation = |rotation| {
        let mut settings = row([cube(), cube()]);
        settings.base.sub_shapes[1].rotation = rotation;
        error(&settings)
    };
    for rotation in [Quat::new(0.0, 0.0, 0.0, f32::NAN), Quat::new(0.0, 0.1, 0.0, 1.0)] {
        assert_eq!(bad_rotation(rotation), "Rotation needs to be normalized!");
    }
    // C++ crashes
    let mut settings = row([cube(), cube()]);
    settings.base.sub_shapes[1].shape = ShapeSource::default();
    assert_eq!(error(&settings), "Sub shape is null!");
    let settings = row([cube()]);
    let error = StaticCompoundShape::from_settings(&settings).err().unwrap().to_string();
    assert!(error.starts_with("Compound needs at least 2 sub shapes"));
}

/// Each value is finite, but the result is not.
#[test]
fn an_overflow_is_an_error() {
    // The mass of one is infinite, or that of all together
    let heavy = Shape::from(BoxShape::new(Vec3::replicate(1.0e12), 0.0, None).unwrap());
    let sphere = || {
        let mut settings = SphereShapeSettings::new(1.0, None);
        settings.base.density = 3.0e37;
        settings.create().unwrap()
    };
    assert!(sphere().get_mass_properties().mass.is_finite());
    assert_eq!(error(&row([sphere(), sphere(), sphere(), sphere()])), NOT_FINITE);
    // The sum of position * mass is finite here
    let near = |x: f32| (Vec3::new(x, 0.0, 0.0), sphere());
    assert_eq!(error(&settings([near(0.1), near(0.2), near(0.1), near(0.2)])), NOT_FINITE);
    assert_eq!(error(&row([heavy, cube()])), NOT_FINITE);
    // The bounds: two corners are finite, but not their distance
    let far = |x: f32| (Vec3::new(x, 0.0, 0.0), empty());
    assert!(settings([far(1.0e19), far(-1.0e19)]).create().is_ok());
    assert_eq!(error(&settings([far(1.9e19), far(-1.9e19)])), NOT_FINITE);
    let plane = |half_extent| {
        let shape = PlaneShape::new(Plane::new(Vec3::axis_y(), 0.0), None, half_extent).unwrap();
        settings([(Vec3::zero(), shape.into()), (Vec3::zero(), empty())])
    };
    assert!(plane(1.0e38).create().is_ok());
    assert_eq!(error(&plane(2.0e38)), NOT_FINITE);
}

fn restore_alone(shape: &Shape) -> Shape {
    let mut data = Vec::new();
    shape.save_binary_state(&mut data).unwrap();
    Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut &data[..])).unwrap()
}

#[test]
fn the_number_of_children_must_be_right() {
    let shape = row([cube(), cube()]).create().unwrap();
    for children in [&[][..], &[Some(cube())], &[Some(cube()), None], &[None, None], &[const { None }; 3]] {
        let mut restored = restore_alone(&shape);
        query(&restored); // The children are empty shapes
        assert!(restored.restore_sub_shape_state(children).is_err());
    }
    let children = [Some(cube()), Some(cube()), Some(cube())];
    assert!(restore_alone(&shape).restore_sub_shape_state(&children).is_err());
    let children = [Some(cube()), None, Some(cube())];
    assert!(restore_alone(&shape).restore_sub_shape_state(&children).is_err());
    let children = [Some(cube()), Some(cube())];
    let mut restored = restore_alone(&shape);
    restored.restore_sub_shape_state(&children).unwrap();
    assert_eq!(save(&restored), save(&shape));
}

/// The center of mass, the bounds and the inner radius come after the type and the user data.
#[test]
fn wrong_saved_values_are_errors() {
    let mut data = Vec::new();
    row([cube(), cube()]).create().unwrap().save_binary_state(&mut data).unwrap();
    let read = |data: &[u8]| Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut &data[..]));
    for value in 0..10 {
        let mut data = data.clone();
        data[9 + 4 * value..][..4].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(read(&data).is_err(), "{value}");
    }
    // The size of the bounds is infinite
    let mut large = data.clone();
    large[21..25].copy_from_slice(&(-3.0e38_f32).to_le_bytes());
    large[33..37].copy_from_slice(&3.0e38_f32.to_le_bytes());
    assert!(read(&large).is_err());
    let mut swapped = data.clone();
    swapped[21..45].rotate_left(12);
    assert!(read(&swapped).is_err());

    // One child: no other error than the number
    let (count, nodes) = (49, 49 + 4 + 2 * 28);
    assert_eq!([data[count], data[nodes]], [2, 1]);
    let mut one = data[..count].to_vec();
    one.extend(1_u32.to_le_bytes());
    one.extend(&data[count + 4..][..28]);
    one.extend(&data[nodes..]);
    let children: Vec<usize> = (one.len() - 16..one.len()).step_by(4).collect();
    let second = children.iter().find(|&&at| one[at..at + 4] == 0x8000_0001_u32.to_le_bytes()).unwrap();
    one[*second..*second + 4].copy_from_slice(&0x7fff_ffff_u32.to_le_bytes());
    assert!(read(&one).is_err());
}

/// Changes the nodes of a tree with 2 levels: 5 empty shapes on a line.
#[test]
fn a_damaged_tree_is_an_error() {
    let shape = row([empty(), empty(), empty(), empty(), empty()]).create().unwrap();
    let mut data = Vec::new();
    shape.save_binary_state(&mut data).unwrap();
    let nodes = data.len() - 2 * 64;
    let read = |data: &[u8]| Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut &data[..]));
    assert!(read(&data).is_ok());
    assert_eq!(data[nodes - 4..nodes], 2_u32.to_le_bytes());

    let child = |node: usize, child: usize| nodes + 64 * node + 48 + 4 * child;
    let places: Vec<usize> = (0..8).map(|n| child(n / 4, n % 4)).collect();
    let get = |at: usize| u32::from_le_bytes(data[at..at + 4].try_into().unwrap());
    let invalid = 0x7fff_ffff;
    assert_eq!(places.iter().filter(|&&at| get(at) == 1).count(), 1);
    for &at in places.iter().filter(|&&at| get(at) != invalid) {
        // A cycle, a node or shape that does not exist, one that is there twice, and one that is not there
        for value in [0, 1, 2, 0x8000_0000, 0x8000_0004, 0x8000_0005, 0xffff_ffff, invalid] {
            let mut data = data.clone();
            data[at..at + 4].copy_from_slice(&value.to_le_bytes());
            assert_eq!(read(&data).is_ok(), value == get(at), "{at} {value:x}");
        }
    }
    // A bound that is NaN
    for at in (0..24).flat_map(|half| [nodes + 2 * half, nodes + 64 + 2 * half]) {
        let mut data = data.clone();
        data[at..at + 2].copy_from_slice(&0x7e00_u16.to_le_bytes());
        assert!(read(&data).is_err(), "{at}");
    }
    // No nodes
    data.truncate(nodes);
    data[nodes - 4..].fill(0);
    assert!(read(&data).is_err());
}

/// The number of children is wrong, but the memory grows only with the data.
#[test]
fn a_wrong_length_does_not_allocate() {
    let mut data = Vec::new();
    row([cube(), cube()]).create().unwrap().save_binary_state(&mut data).unwrap();
    let count = data.len() - 64 - 4 - 2 * 28 - 4;
    assert_eq!(data[count..count + 4], 2_u32.to_le_bytes());
    for (at, value) in [(count, u32::MAX), (data.len() - 68, u32::MAX)] {
        let mut data = data.clone();
        data[at..at + 4].copy_from_slice(&value.to_le_bytes());
        assert!(Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut &data[..])).is_err());
    }
}

const TOO_DEEP: &str = "Too many shapes in shapes";
const TOO_MANY_BITS: &str = "Compound hierarchy is too deep and exceeds the amount of available sub shape ID bits";

/// Each level takes a bit of the path.
#[test]
fn the_path_has_32_bits() {
    let mut shape = cube();
    for level in 1..=32 {
        shape = row([empty(), shape]).create().unwrap();
        assert_eq!((shape.get_sub_shape_id_bits_recursive(), shape.get_depth()), (level, level + 1));
    }
    let (leaf, remainder) = shape.get_leaf_shape(SubShapeID::from_value(u32::MAX)).unwrap();
    assert_eq!((leaf.get_sub_type(), remainder), (EShapeSubType::Box, SubShapeID::default()));
    query(&shape);
    query(&restore(&save(&shape)).unwrap().unwrap());
    assert_eq!(error(&row([shape.clone(), cube()])), TOO_MANY_BITS);
    // Also when the child comes after the values
    let mut restored = restore_alone(&row([cube(), cube()]).create().unwrap());
    assert!(restored.restore_sub_shape_state(&[Some(shape), Some(cube())]).is_err());
}

#[test]
fn the_depth_has_a_limit() {
    let decorate = |depth: u32| {
        let sphere = Shape::from(SphereShape::new(1.0, None).unwrap());
        (1..depth).fold(sphere, |inner, _| ScaledShape::new(inner, Vec3::one()).unwrap().into())
    };
    let shape = row([cube(), decorate(99)]).create().unwrap();
    assert_eq!(shape.get_depth(), 100);
    assert_eq!(restore(&save(&shape)).unwrap().unwrap().get_depth(), 100);
    assert_eq!(error(&row([cube(), decorate(100)])), TOO_DEEP);
    assert_eq!(error(&row([cube(), shape])), TOO_DEEP);

    // Settings in settings end before the stack does
    let cube: Arc<dyn ShapeSettings> = Arc::new(SphereShapeSettings::new(1.0, None));
    let chain = (0..5_000).fold(cube, |inner, _| {
        let mut settings = StaticCompoundShapeSettings::default();
        settings.base.add_shape(Vec3::zero(), Quat::identity(), inner.clone(), 0);
        settings.base.add_shape(Vec3::one(), Quat::identity(), inner, 0);
        Arc::new(settings)
    });
    assert_eq!(chain.create().unwrap_err().to_string(), TOO_DEEP);
}

/// Children can be shared, so a small file can have very many shapes.
#[test]
fn the_number_of_leaves_has_a_limit() {
    let many = |shape: Shape, count: usize| settings(vec![(Vec3::zero(), shape); count]);
    let shape = many(empty(), 4096).create().unwrap();
    let shape = ScaledShape::new(shape, Vec3::one()).unwrap().into();
    assert!(many(Shape::clone(&shape), 4096).create().is_ok());
    assert_eq!(error(&many(shape, 4097)), TOO_DEEP);
}

/// Pairs left and right of the center of mass. Each node takes 2 shapes from the far end of a side.
#[test]
fn the_tree_has_a_limit() {
    let pairs = |count: usize| {
        let x = successors(Some(1.0e-17_f32), |x| Some(2.5 * x)).take(count).flat_map(|x| [x, -x]);
        settings(x.map(|x| (Vec3::new(x, 0.0, 0.0), empty())))
    };
    let shape = pairs(85).create().unwrap();
    let restored = restore(&save(&shape)).unwrap().unwrap();
    for shape in [shape, restored] {
        let mut found = [0; 200];
        let count = as_compound(&shape).get_intersecting_sub_shapes(&AABox::biggest(), &mut found);
        assert_eq!(count, 170);
        assert!(found[..count].iter().copied().collect::<BTreeSet<_>>().into_iter().eq(0..170));
    }
    assert_eq!(error(&pairs(86)), TOO_MANY_BITS);
}

/// A path from another shape.
#[test]
fn a_wrong_path_has_no_result() {
    let shape = row([cube(), cube(), cube()]).create().unwrap();
    let id = SubShapeID::from_value(!0);
    assert!(as_compound(&shape).get_sub_shape_index_from_id(id).is_none());
    assert!(shape.get_leaf_shape(id).is_none());
    assert_eq!(shape.get_surface_normal(id, Vec3::one()), Vec3::zero());
    assert_eq!(shape.get_sub_shape_user_data(id), 0);
    assert!(Arc::ptr_eq(&shape.get_material(id), default_physics_material()));
    let mut face = Face::default();
    shape.get_supporting_face(id, Vec3::one(), Vec3::one(), Mat44::identity(), &mut face);
    assert_eq!(face.len(), 0);
    let (child, _) = shape.get_sub_shape_transformed_shape(id, Vec3::zero(), Quat::identity(), Vec3::one());
    assert!(child.shape.is_none());
}

#[test]
fn each_child_has_its_material_and_user_data() {
    let materials: [PhysicsMaterialRef; 3] = std::array::from_fn(|_| Arc::new(PhysicsMaterialBase) as _);
    let spheres = materials.each_ref().map(|m| SphereShape::new(1.0, Some(m.clone())).unwrap().into());
    let mut settings = row(spheres);
    settings.base.base.user_data = 5;
    let mut compound = StaticCompoundShape::from_settings(&settings).unwrap();
    compound.set_compound_user_data(1, 9);
    assert_eq!(compound.get_sub_shapes().iter().map(|s| s.get_user_data()).collect::<Vec<_>>(), [0, 9, 2]);
    let shape = Shape::from(compound);
    assert_eq!(shape.get_user_data(), 5);
    for (index, material) in materials.iter().enumerate() {
        let id = as_compound(&shape).get_sub_shape_id_from_index(index, SubShapeIDCreator::default()).get_id();
        assert!(Arc::ptr_eq(&shape.get_material(id), material));
    }
}

/// There is no place for a result.
#[test]
fn the_search_stops_when_the_array_is_full() {
    let shape = row([cube(), cube(), cube()]).create().unwrap();
    let (compound, bounds) = (as_compound(&shape), AABox::biggest());
    let large = OrientedBox { orientation: Mat44::identity(), half_extents: Vec3::replicate(1000.0) };
    for length in 0..5 {
        let mut found = vec![7; length];
        assert_eq!(compound.get_intersecting_sub_shapes(&bounds, &mut found), length.min(3));
        assert_eq!(compound.get_intersecting_sub_shapes_oriented(&large, &mut found), length.min(3));
    }
}

#[test]
fn a_wrong_scale_is_an_error() {
    let shape = nested();
    assert_eq!(shape.scale_shape(Vec3::zero()).unwrap_err().to_string(), "Can't use zero scale!");
    for bad in [f32::NAN, f32::INFINITY] {
        assert_eq!(shape.scale_shape(Vec3::new(1.0, bad, 1.0)).unwrap_err().to_string(), "Invalid scale");
    }
    assert!(shape.scale_shape(Vec3::new(1.0, 0.0, 1.0)).is_err());
    for large in [1.0e15, 1.0e30, f32::MAX] {
        let _ = shape.scale_shape(Vec3::new(1.0, large, 2.0)); // It does not panic
    }
}

/// The scale 1:500 makes the rotations of the leaves inexact. C++ asserts in a debug build. The hashes are from its release
/// build.
#[test]
#[cfg_attr(debug_assertions, should_panic(expected = "is_normalized"))]
fn scale_shape_allows_inexact_rotations() {
    let (cube, rotation) = (cube(), Quat::rotation(Vec3::new(1.0, 3.0, 3.0).normalized(), 1.7));
    let mut settings = row([cube.clone(), cube.clone()]);
    settings.base.sub_shapes.iter_mut().for_each(|s| s.rotation = rotation);
    let one = Shape::from(RotatedTranslatedShape::new(Vec3::axis_x(), rotation, cube).unwrap());
    for (shape, hash) in [(one, 0xcba9_77f0_3a08_b204), (settings.create().unwrap(), 0x40dc_8eb2_336c_8eab)] {
        let data = save(&shape.scale_shape(Vec3::new(1.0, 0.002, 1.0)).unwrap());
        assert_eq!(hash_bytes(&data, HASH_SEED), hash);
        let restored = restore(&data).unwrap().unwrap();
        assert_eq!(save(&restored), data);
        query(&restored);
    }
}

/// How near 0 or 1 a scale must be.
#[test]
fn scale_shape_has_tolerances() {
    let uniform = |scale: f32| cube().scale_shape(Vec3::replicate(scale));
    assert_eq!(uniform(0.9e-6).unwrap_err().to_string(), "Can't use zero scale!");
    assert!(uniform(1.1e-6).is_ok());
    let sub_type = |shape: Shape, x: f32| shape.scale_shape(Vec3::new(x, 1.0, 1.0)).unwrap().get_sub_type();
    assert_eq!(sub_type(cube(), 1.0 + 0.8e-6), EShapeSubType::Box);
    assert_eq!(sub_type(cube(), 1.0 + 1.2e-6), EShapeSubType::Scaled);
    // Also for a leaf. The rotated one does not allow the scale.
    let half = ScaledShape::new(cube(), Vec3::new(0.5, 1.0, 1.0)).unwrap().into();
    let mut settings = row([half, cube()]);
    settings.base.sub_shapes[1].rotation = Quat::rotation(Vec3::axis_z(), 1.0);
    let shape = settings.create().unwrap();
    for (x, expected) in [(2.0 + 1.4e-6, EShapeSubType::Box), (2.0 + 2.8e-6, EShapeSubType::Scaled)] {
        let shape = shape.scale_shape(Vec3::new(x, 1.0, 1.0)).unwrap();
        assert_eq!(as_compound(&shape).get_sub_shapes()[0].get_shape().get_sub_type(), expected);
    }
}

/// The rotation of a child can be inexact by 1e-5, and one that is closer than 1e-6 to the identity is stored as such.
#[test]
fn rotations_have_tolerances() {
    let create = |rotation| {
        let mut settings = row([cube(), cube()]);
        settings.base.sub_shapes[1].rotation = rotation;
        settings.create()
    };
    assert!(create(Quat::new(0.0, 0.0, 0.0, 1.000_002)).is_ok());
    assert!(create(Quat::new(0.0, 0.0, 0.0, 1.000_02)).is_err());
    let exact = save(&create(Quat::identity()).unwrap());
    for w in [1.0, -1.0] {
        assert_eq!(save(&create(Quat::new(0.9e-6, 0.0, 0.0, w)).unwrap()), exact);
        assert_ne!(save(&create(Quat::new(1.1e-6, 0.0, 0.0, w)).unwrap()), exact);
    }
}

/// `scale_shape` makes shapes with an inexact rotation, so a file can have each finite one.
#[test]
fn a_file_can_have_an_inexact_rotation() {
    let compound = row([cube(), cube()]).create().unwrap();
    let rotated = RotatedTranslatedShape::new(Vec3::one(), Quat::identity(), cube()).unwrap().into();
    for (shape, rotation) in [(compound, 4 + 49 + 4 + 16), (rotated, 4 + 9 + 12)] {
        for (x, is_valid) in [(1.000_02_f32, true), (3.0, true), (1.0e30, false), (f32::NAN, false)] {
            let mut data = save(&shape);
            data[rotation..][..4].copy_from_slice(&x.to_le_bytes());
            let restored = restore(&data);
            assert_eq!(restored.is_ok(), is_valid, "{x}");
            if let Ok(Some(restored)) = restored {
                assert_eq!(save(&restored), data);
            }
        }
    }
}

/// Each node has a shape and the next node, the last one 2 shapes.
#[test]
fn a_file_has_a_level_limit() {
    let read = |levels: u32| {
        let shape = settings(vec![(Vec3::zero(), empty()); levels as usize + 1]).create().unwrap();
        let mut data = Vec::new();
        shape.save_binary_state(&mut data).unwrap();
        data.truncate(49 + 4 + 28 * (levels as usize + 1));
        data.extend(levels.to_le_bytes());
        for level in 0..levels {
            data.extend([0; 48]);
            let next = if level + 1 < levels { level + 1 } else { levels | 0x8000_0000 };
            data.extend([level | 0x8000_0000, next, 0x7fff_ffff, 0x7fff_ffff].iter().flat_map(|c| c.to_le_bytes()));
        }
        Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut &data[..]))
    };
    assert!(read(42).is_ok());
    assert!(read(43).is_err());
}

/// 5 children need a second node.
#[test]
fn the_size_includes_the_nodes() {
    let size = |n| settings(vec![(Vec3::zero(), empty()); n]).create().unwrap().get_stats().size_bytes;
    let [child, child_and_node] = [size(4) - size(3), size(5) - size(4)];
    assert!(child_and_node > child);
}

/// The test of a rotated scale has a fixed tolerance, so a large uniform scale needs its own test.
#[test]
fn a_uniform_scale_is_always_valid() {
    let shape = nested();
    for scale in [0.01, 1.0, 100.0, 1.0e4] {
        assert!(shape.is_valid_scale(Vec3::replicate(scale)));
        assert!((1..20).map(|n| Quat::rotation(Vec3::new(1.0, 2.0, 2.0) / 3.0, 0.3 * n as f32)).all(|rotation| {
            let mut settings = row([cube(), cube()]);
            settings.base.sub_shapes[1].rotation = rotation;
            settings.create().unwrap().is_valid_scale(Vec3::replicate(scale))
        }));
    }
}

fn sphere(radius: f32) -> Shape {
    SphereShape::new(radius, None).unwrap().into()
}

/// The number of the child that the ray hits first, and the fraction. The origin is in the space of the settings.
fn cast_ray(settings: &StaticCompoundShapeSettings, origin: Vec3, direction: Vec3) -> Option<(usize, f32)> {
    let (shape, mut hit) = (settings.create().unwrap(), RayCastResult::default());
    let ray = RayCast { origin: origin - shape.get_center_of_mass(), direction };
    let is_hit = shape.cast_ray(&ray, SubShapeIDCreator::default(), &mut hit);
    is_hit.then(|| (as_compound(&shape).get_sub_shape_index_from_id(hit.sub_shape_id2).unwrap().0, hit.fraction))
}

#[test]
fn a_ray_visits_the_children_in_order() {
    let plane = Shape::from(PlaneShape::new(Plane::new(Vec3::axis_y(), -1.0), None, 1.0).unwrap());
    // It starts in both and stops at the first hit
    let both = settings([(Vec3::zero(), sphere(10.0)), (Vec3::zero(), plane.clone())]);
    assert_eq!(cast_ray(&both, Vec3::zero(), Vec3::axis_x()), Some((0, 0.0)));
    // It goes through the plane before the sphere, but reaches the bounds of the plane after it
    let small = settings([(Vec3::zero(), plane), (Vec3::new(-2.0, 0.9, 0.0), sphere(0.1))]);
    let (child, fraction) = cast_ray(&small, Vec3::new(-10.0, 1.5, 0.0), Vec3::new(20.0, -1.5, 0.0)).unwrap();
    assert!(child == 1 && fraction > 0.39);
    // It hits the first sphere and then goes through a corner of the bounds of the second one
    let corner = settings([(Vec3::zero(), sphere(1.0)), (Vec3::new(0.3, 1.8, 0.9), sphere(1.0))]);
    let (child, fraction) = cast_ray(&corner, Vec3::new(-10.0, 0.9, 0.0), 20.0 * Vec3::axis_x()).unwrap();
    assert!(child == 0 && fraction > 0.47);
}

/// The boxes are 2 x 1 x 3 after the rotation, and 6 x 1 x 3 with the scale.
#[test]
fn a_cast_rotates_the_scale() {
    let mut settings = settings([(Vec3::zero(), cube()), (Vec3::zero(), cube())]);
    settings.base.sub_shapes.iter_mut().for_each(|s| s.rotation = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI));
    let (compound, sphere, scale) = (settings.create().unwrap(), sphere(0.5), Vec3::new(3.0, 1.0, 1.0));
    let id = SubShapeIDCreator::default();
    for (shape1, shape2, scale1, scale2) in
        [(&compound, &sphere, scale, Vec3::one()), (&sphere, &compound, Vec3::one(), scale)]
    {
        for (x, y, num_hits) in [(6.4, 0.0, 2), (6.6, 0.0, 0), (0.0, 1.4, 2), (0.0, 1.6, 0)] {
            let mut all = AllHitCollisionCollector::default();
            CollisionDispatch::cast_shape_vs_shape_local_space(
                &ShapeCast::new(shape1, scale1, Mat44::translation(Vec3::new(x, y, -10.0)), 20.0 * Vec3::axis_z()),
                &ShapeCastSettings::default(),
                shape2,
                scale2,
                ShapeFilterArg::default(),
                &Mat44::identity(),
                id,
                id,
                &mut all,
            );
            assert_eq!(all.hits.len(), num_hits, "{x} {y}");
        }
    }
}

#[test]
fn one_child_needs_no_compound() {
    let (cube, rotation) = (cube(), Quat::rotation(Vec3::axis_x(), 1.0));
    let create = |position, rotation| {
        let mut settings = StaticCompoundShapeSettings::default();
        settings.base.add_shape(position, rotation, cube.clone(), 0);
        settings.create().unwrap()
    };
    assert_eq!(save(&create(Vec3::zero(), Quat::identity())), save(&cube));
    for (position, rotation) in [(Vec3::axis_x(), Quat::identity()), (Vec3::zero(), rotation)] {
        let shape = create(position, rotation);
        let expected = RotatedTranslatedShape::new(position, rotation, cube.clone()).unwrap().into();
        assert_eq!(save(&shape), save(&expected));
    }
}

/// -1 is the same rotation as 1.
#[test]
fn the_negative_identity_is_no_rotation() {
    let mut settings = row([cube(), cube()]);
    settings.base.sub_shapes[1].rotation = -Quat::identity();
    assert_eq!(save(&settings.create().unwrap()), save(&row([cube(), cube()]).create().unwrap()));
}

/// A leaf whose scale becomes 1 gets no [`ScaledShape`].
#[test]
fn scale_shape_can_remove_a_scale() {
    let scaled = ScaledShape::new(cube(), Vec3::new(0.5, 1.0, 1.0)).unwrap().into();
    let mut settings = row([scaled, cube()]);
    settings.base.sub_shapes[1].rotation = Quat::rotation(Vec3::axis_z(), 1.0);
    let shape = settings.create().unwrap().scale_shape(Vec3::new(2.0, 1.0, 1.0)).unwrap();
    let types: Vec<_> = as_compound(&shape).get_sub_shapes().iter().map(|s| s.get_shape().get_sub_type()).collect();
    assert_eq!(types, [EShapeSubType::Box, EShapeSubType::Scaled]);
}

/// The shape passes a child at 0.05, which is less than the extra radius.
#[test]
fn a_cast_finds_a_child_in_the_extra_radius() {
    let shape = row([cube(), cube()]).create().unwrap();
    let sphere = SphereShape::new(0.5, None).unwrap().into();
    let mut settings = ShapeCastSettings::default();
    for (extra_convex_radius, num_hits) in [(0.0, 0), (0.1, 1)] {
        settings.extra_convex_radius = extra_convex_radius;
        // The left box is from x = -3 to -1 around the center of mass
        let start = Mat44::translation(Vec3::new(-3.55, 0.0, -10.0));
        let (mut all, id) = (AllHitCollisionCollector::default(), SubShapeIDCreator::default());
        CollisionDispatch::cast_shape_vs_shape_local_space(
            &ShapeCast::new(&sphere, Vec3::one(), start, 20.0 * Vec3::axis_z()),
            &settings,
            &shape,
            Vec3::one(),
            ShapeFilterArg::default(),
            &Mat44::identity(),
            id,
            id,
            &mut all,
        );
        assert_eq!(all.hits.len(), num_hits);
    }
}

/// Wants no more after one hit.
struct OneHit<T>(f32, PhantomData<T>);

impl<R, T: CollisionCollectorTraits> CollisionCollector<R, T> for OneHit<T> {
    fn get_early_out_fraction(&self) -> f32 {
        self.0
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.0 = fraction;
    }

    fn set_context(&mut self, _: Option<&TransformedShape>) {}

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    fn add_hit(&mut self, _: &R) {
        self.0 = T::SHOULD_EARLY_OUT_FRACTION;
    }
}

/// Counts the shapes without children.
#[derive(Default)]
struct LeafCounter(Cell<u32>);

impl ShapeFilter for LeafCounter {
    fn should_collide(&self, shape2: &Shape, _: SubShapeID, _: BodyID) -> bool {
        self.0.set(self.0.get() + u32::from(shape2.get_type() == EShapeType::Convex));
        true
    }

    fn should_collide_pair(&self, s1: &Shape, _: SubShapeID, s2: &Shape, _: SubShapeID, _: BodyID) -> bool {
        self.0.set(self.0.get() + u32::from([s1, s2].iter().all(|s| s.get_type() == EShapeType::Convex)));
        true
    }
}

/// A walk ends when the collector has what it wants.
#[test]
fn a_collector_stops_the_walk() {
    fn check<T: CollisionCollectorTraits>(f: impl FnOnce(&mut OneHit<T>, ShapeFilterArg)) {
        let filter = LeafCounter::default();
        f(&mut OneHit(T::INITIAL_EARLY_OUT_FRACTION, PhantomData), ShapeFilterArg::new(&filter));
        assert_eq!(filter.0.get(), 1);
    }
    let shape = settings(vec![(Vec3::zero(), cube()); 6]).create().unwrap();
    let (cube, one, t, id) = (cube(), Vec3::one(), Mat44::identity(), SubShapeIDCreator::default());
    let ray = RayCast { origin: Vec3::zero(), direction: Vec3::axis_x() };
    check(|c, filter| shape.cast_ray_all(&ray, &RayCastSettings::default(), id, c, filter));
    check(|c, filter| shape.collide_point(Vec3::zero(), id, c, filter));
    check(|c, filter| {
        shape.collect_transformed_shapes(&AABox::biggest(), Vec3::zero(), Quat::identity(), one, id, c, filter);
    });
    for (s1, s2) in [(&shape, &cube), (&cube, &shape)] {
        let settings = CollideShapeSettings::default();
        check(|c, filter| {
            CollisionDispatch::collide_shape_vs_shape(s1, s2, one, one, &t, &t, id, id, &settings, c, filter);
        });
        let (cast, settings) = (ShapeCast::new(s1, one, t, one), ShapeCastSettings::default());
        check(|c, filter| {
            CollisionDispatch::cast_shape_vs_shape_local_space(&cast, &settings, s2, one, filter, &t, id, id, c);
        });
    }
}
