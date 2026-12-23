// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Saved shapes that are wrong, or that someone made to do harm.

#[path = "common/test_shape.rs"]
mod test_shape;

use rustyjolt_math::Vec3;
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::Random;
use std::collections::BTreeMap;
use std::io::Result;
use std::sync::Arc;
use test_shape::TestShape;

const USER: u8 = EShapeSubType::UserConvex1 as u8;
const NULL: u32 = !0;

fn factory() -> Factory {
    let mut factory = Factory::default();
    assert!(factory.register(PhysicsMaterialSimple::RTTI));
    assert!(factory.register_sub_type(USER, TestShape::RTTI));
    // Classes that cannot be this shape
    assert!(factory.register_sub_type(EShapeSubType::User1 as u8, TestShape::RTTI));
    assert!(factory.register_sub_type(EShapeSubType::User2 as u8, PhysicsMaterialSimple::RTTI));
    assert!(factory.register_sub_type(EShapeSubType::User3 as u8, <dyn PhysicsMaterial>::RTTI));
    factory
}

fn restore(mut data: &[u8]) -> Result<Option<Shape>> {
    let factory = factory();
    Shape::restore_with_children(&mut StreamIn::new(&mut data, &factory), &mut Vec::new(), &mut Vec::new())
}

fn save(shape: &Shape) -> Vec<u8> {
    let mut data = Vec::new();
    shape.save_with_children(&mut data, &mut ShapeToIDMap::new(), &mut MaterialToIDMap::new()).unwrap();
    data
}

fn error(data: &[u8]) -> String {
    restore(data).unwrap_err().to_string()
}

/// A test shape with children that are already bytes.
fn node(id: u32, children: &[Vec<u8>]) -> Vec<u8> {
    let mut data = Vec::new();
    data.extend(id.to_le_bytes());
    data.push(USER);
    data.extend(0_u64.to_le_bytes());
    data.extend((children.len() as u32).to_le_bytes());
    children.iter().for_each(|child| data.extend(child));
    data.extend(1_u32.to_le_bytes());
    data.extend(NULL.to_le_bytes());
    data
}

fn reference(id: u32) -> Vec<u8> {
    id.to_le_bytes().into()
}

fn tree() -> Shape {
    let material: Option<PhysicsMaterialRef> = Some(Arc::new(PhysicsMaterialSimple::default()));
    let sphere = Shape::from(SphereShape::new(1.0, material.clone()).unwrap());
    let cube = Shape::from(BoxShape::new(Vec3::one(), 0.05, None).unwrap());
    let inner = TestShape { children: vec![Some(cube.clone()), None], material, ..Default::default() }.shape();
    TestShape { children: vec![Some(sphere.clone()), Some(inner), Some(sphere), Some(cube)], ..Default::default() }
        .shape()
}

#[test]
fn a_good_file_keeps_shared_shapes_shared() {
    let data = save(&tree());
    let shape = restore(&data).unwrap().unwrap();
    assert_eq!(save(&shape), data);
    let children = shape.save_sub_shape_state();
    let [Some(sphere), Some(inner), Some(sphere2), Some(cube)] = &children[..] else { panic!("{children:?}") };
    assert!(sphere.ptr_eq(sphere2) && inner.save_sub_shape_state()[0].as_ref().unwrap().ptr_eq(cube));
    assert!(Arc::ptr_eq(&sphere.get_material(SubShapeID::default()), &inner.get_material(SubShapeID::default())));
    assert!(restore(&reference(NULL)).unwrap().is_none());
}

#[test]
fn a_file_that_ends_too_early_is_an_error() {
    let data = save(&tree());
    for length in 0..data.len() {
        assert_eq!(restore(&data[..length]).unwrap_err().kind(), std::io::ErrorKind::UnexpectedEof, "{length}");
    }
}

/// Wrong bytes give an error or another shape. A length that is too large must not reserve memory.
#[test]
fn wrong_bytes_do_not_panic() {
    let data = save(&tree());
    for at in 0..data.len() {
        for value in 0..=255 {
            let mut data = data.clone();
            data[at] = value;
            if let Ok(Some(shape)) = restore(&data) {
                shape.get_local_bounds();
                assert_eq!(save(&restore(&save(&shape)).unwrap().unwrap()), save(&shape));
            }
        }
    }
    let mut random = Random::new(1);
    for _ in 0..20_000 {
        let mut data = data.clone();
        for _ in 0..4 {
            let at = random.bits() as usize % data.len();
            data[at] = random.bits() as u8;
        }
        let _ = restore(&data);
    }
}

#[test]
fn a_shape_cannot_contain_itself() {
    assert_eq!(error(&node(0, &[reference(0)])), "A shape contains itself");
    assert_eq!(error(&node(0, &[node(1, &[reference(0)])])), "A shape contains itself");
    assert!(restore(&node(0, &[node(1, &[]), reference(1)])).is_ok());
    assert_eq!(error(&node(0, &[reference(2)])), "Shape number out of order");
    assert_eq!(error(&node(1, &[])), "Shape number out of order");
}

#[test]
fn the_depth_has_a_limit() {
    let nested = |depth: u32| (0..depth).rev().fold(Vec::new(), |inner: Vec<Vec<u8>>, id| vec![node(id, &inner)]);
    assert_eq!(restore(&nested(100)[0]).unwrap().unwrap().get_depth(), 100);
    assert_eq!(error(&nested(101)[0]), "Too many objects in objects");
    // Without a limit this uses all of the stack
    assert_eq!(error(&nested(10_000)[0]), "Too many objects in objects");

    // Each child refers to the one before, so the file is flat but the shapes are not
    let chain = |length: u32| {
        let child = |id| if id == 1 { node(1, &[]) } else { node(id, &[reference(id - 1)]) };
        node(0, &(1..=length).map(child).collect::<Vec<_>>())
    };
    assert_eq!(restore(&chain(99)).unwrap().unwrap().get_depth(), 100);
    assert_eq!(error(&chain(100)), "Too many shapes in shapes");
    assert_eq!(error(&chain(100_000)), "Too many shapes in shapes");

    // The same in code
    let mut shape = TestShape::default().shape();
    for _ in 1..100 {
        shape = TestShape { children: vec![Some(shape)], ..Default::default() }.shape();
    }
    let children = [Some(shape.clone())];
    assert!(TestShape::default().shape().restore_sub_shape_state(&children).is_err());
    assert!(Shape::custom(Arc::new(TestShape { children: children.into(), ..Default::default() })).is_err());
    assert_eq!(restore(&save(&shape)).unwrap().unwrap().get_depth(), 100);
}

/// Each shape has the next one twice, so there are 2^100 paths in a small file.
#[test]
fn shared_children_take_no_extra_time() {
    let inner = |inner: Vec<u8>, id| node(id, &[inner, reference(id + 1)]);
    let shape = restore(&(0..99).rev().fold(node(99, &[]), inner)).unwrap().unwrap();
    assert_eq!(shape.get_depth(), 100);
    // The number of triangles is 2^100 - 1 in 32 bits
    let stats = shape.get_stats_recursive(&mut BTreeMap::new());
    assert_eq!(stats, Stats { size_bytes: 1000, num_triangles: u32::MAX });
}

#[test]
fn a_type_that_cannot_be_created_is_an_error() {
    let restore = |sub_type: u8| {
        let mut data = [0; 100];
        data[0] = sub_type;
        Shape::restore_from_binary_state(&mut StreamIn::new(&mut &data[..], &factory()))
    };
    assert_eq!(restore(EShapeSubType::User1 as u8).unwrap_err().to_string(), "The class has another type of shape");
    // A sphere without a radius is not valid, but a box, cylinder or triangle can be a point, a compound can be empty
    // and a file can have any finite rotation
    use EShapeSubType::{Box, Cylinder, Empty, MutableCompound, OffsetCenterOfMass, RotatedTranslated, Triangle};
    let valid =
        [Box, Triangle, Cylinder, MutableCompound, RotatedTranslated, OffsetCenterOfMass, Empty].map(|s| s as u8);
    for sub_type in (0..=255).filter(|&sub_type| sub_type != USER) {
        assert_eq!(restore(sub_type).is_ok(), valid.contains(&sub_type), "{sub_type}");
    }
    assert!(restore(USER).is_ok());
}
