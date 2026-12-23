// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Settings, saved bytes and paths of static compound shapes that are wrong.

use rustyjolt_geometry::{AABox, OrientedBox, Plane};
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::Random;
use std::io::{ErrorKind, Result};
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
            query(&shape);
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
    assert_eq!(error(&row([heavy, cube()])), NOT_FINITE);
    // The bounds: two corners are finite, but not their distance
    let far = |x: f32| (Vec3::new(x, 0.0, 0.0), empty());
    assert!(settings([far(1.0e19), far(-1.0e19)]).create().is_ok());
    assert_eq!(error(&settings([far(1.9e19), far(-1.9e19)])), NOT_FINITE);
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
    let mut restored = restore_alone(&shape);
    restored.restore_sub_shape_state(&children[..2]).unwrap();
    assert_eq!(save(&restored), save(&shape));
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
    let pairs = |count: i32| {
        let x = (0..count).map(|n| 2.5_f32.powi(n - 43)).flat_map(|x| [x, -x]);
        settings(x.map(|x| (Vec3::new(x, 0.0, 0.0), empty())))
    };
    let shape = pairs(85).create().unwrap();
    let restored = restore(&save(&shape)).unwrap().unwrap();
    for shape in [shape, restored] {
        let mut found = [0; 200];
        let count = as_compound(&shape).get_intersecting_sub_shapes(&AABox::biggest(), &mut found);
        found[..count].sort_unstable();
        assert!(found[..count].iter().copied().eq(0..170));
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
