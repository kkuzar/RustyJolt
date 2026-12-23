// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Settings and saved bytes of decorated shapes, planes and empty shapes that are wrong.

use rustyjolt_geometry::{AABox, Plane};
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

fn plane() -> Shape {
    PlaneShape::new(Plane::new(Vec3::axis_y(), 0.5), None, 10.0).unwrap().into()
}

fn decorate(inner: Shape) -> Shape {
    let scaled = ScaledShape::new(inner, Vec3::new(-1.0, 2.0, 1.0)).unwrap();
    let rotation = Quat::rotation(Vec3::axis_z(), 1.0);
    let rotated = RotatedTranslatedShape::new(Vec3::one(), rotation, scaled.into()).unwrap();
    OffsetCenterOfMassShape::new(rotated.into(), Vec3::axis_x()).unwrap().into()
}

fn shapes() -> [Shape; 3] {
    [cube(), plane(), EmptyShape::new(Vec3::one()).unwrap().into()].map(decorate)
}

/// All queries end without a panic, also with a path that does not exist.
fn query(shape: &Shape) {
    let (one, transform, id) = (Vec3::one(), Mat44::identity(), SubShapeIDCreator::default());
    let filter = ShapeFilterArg::default();
    let scale = shape.make_scale_valid(one);
    shape.get_center_of_mass();
    shape.get_local_bounds();
    shape.get_mass_properties();
    shape.get_volume();
    shape.is_valid_scale(one);
    shape.get_world_space_bounds(transform, scale);
    shape.get_leaf_shape(SubShapeID::from_value(5)).unwrap();
    shape.get_sub_shape_user_data(SubShapeID::from_value(5));
    shape.get_surface_normal(SubShapeID::default(), one);
    shape.get_supporting_face(SubShapeID::default(), one, scale, transform, &mut Face::default());
    let ray = RayCast { origin: 5.0 * one, direction: -10.0 * one };
    shape.cast_ray(&ray, id, &mut RayCastResult::default());
    shape.cast_ray_all(&ray, &RayCastSettings::default(), id, &mut AllHitCollisionCollector::default(), filter);
    shape.collide_point(one, id, &mut AllHitCollisionCollector::default(), filter);
    shape.collide_soft_body_vertices(transform, scale, &mut [CollideSoftBodyVertex::default()], 0);
    let (zero, no_rotation, mut leaves) = (Vec3::zero(), Quat::identity(), AllHitCollisionCollector::default());
    let bounds = AABox::biggest();
    shape.collect_transformed_shapes(&bounds, zero, no_rotation, scale, id, &mut leaves, filter);
    shape.transform_shape(transform, &mut leaves);
    assert_eq!(leaves.hits.len(), 2);
}

#[test]
fn a_file_that_ends_too_early_is_an_error() {
    for shape in shapes() {
        let data = save(&shape);
        query(&restore(&data).unwrap().unwrap());
        for length in 0..data.len() {
            assert_eq!(restore(&data[..length]).unwrap_err().kind(), ErrorKind::UnexpectedEof, "{length}");
        }
    }
}

/// As in C++, a debug build asserts when a query uses a rotation that is not normalized. A release build must not panic.
fn asserts(shape: &Shape) -> bool {
    let is_inexact = |rotation: Quat| !rotation.is_normalized(1.0e-5);
    cfg!(debug_assertions)
        && (match shape {
            Shape::RotatedTranslated(shape) => is_inexact(shape.get_rotation()),
            _ => false,
        } || shape.save_sub_shape_state().iter().flatten().any(asserts))
}

/// Wrong bytes give an error or another shape that works.
#[test]
fn wrong_bytes_do_not_panic() {
    let mut random = Random::new(1);
    for shape in shapes() {
        let data = save(&shape);
        let test = |data: &[u8]| {
            if let Ok(Some(shape)) = restore(data) {
                assert_eq!(save(&restore(&save(&shape)).unwrap().unwrap()), save(&shape));
                if !asserts(&shape) {
                    query(&shape);
                }
            }
        };
        for at in 0..data.len() {
            for value in 0..=255 {
                let mut data = data.clone();
                data[at] = value;
                test(&data);
            }
        }
        // Numbers that are NaN, infinite or very large
        for at in 0..data.len() - 3 {
            for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, f32::MAX, 1.0e30, 1.0e-30, 0.0] {
                let mut data = data.clone();
                data[at..at + 4].copy_from_slice(&value.to_le_bytes());
                test(&data);
            }
        }
        for _ in 0..5_000 {
            let mut data = data.clone();
            for _ in 0..4 {
                let at = random.bits() as usize % data.len();
                data[at] = random.bits() as u8;
            }
            test(&data);
        }
    }
}

fn error(settings: impl ShapeSettings) -> String {
    settings.create().unwrap_err().to_string()
}

#[test]
fn wrong_values_are_errors() {
    let cube = cube();
    for bad in [f32::NAN, f32::INFINITY] {
        let v = Vec3::new(1.0, bad, 1.0);
        assert_eq!(error(ScaledShapeSettings::new(cube.clone(), v)), "Invalid scale");
        let settings = RotatedTranslatedShapeSettings::new(v, Quat::identity(), cube.clone());
        assert_eq!(error(settings), "Invalid position");
        let settings = RotatedTranslatedShapeSettings::new(Vec3::zero(), Quat::new(0.0, 0.0, 0.0, bad), cube.clone());
        assert_eq!(error(settings), "Rotation needs to be normalized!");
        assert_eq!(error(OffsetCenterOfMassShapeSettings::new(v, cube.clone())), "Invalid offset");
        assert_eq!(error(EmptyShapeSettings::new(v)), "Invalid center of mass");
        assert_eq!(
            error(PlaneShapeSettings::new(Plane::new(v, 0.0), None, 1.0)),
            "Plane normal needs to be normalized!"
        );
        let plane =
            |constant, half_extent| PlaneShapeSettings::new(Plane::new(Vec3::axis_y(), constant), None, half_extent);
        assert_eq!(error(plane(bad, 1.0)), "Invalid plane or half extent");
        assert_eq!(error(plane(0.0, bad)), "Invalid plane or half extent");
    }
    assert_eq!(error(ScaledShapeSettings::default()), "Inner shape is null!");
}

/// Each value is finite, but the center of mass is not.
#[test]
fn an_overflow_of_the_center_of_mass_is_an_error() {
    let far = |x| Shape::from(EmptyShape::new(Vec3::new(x, 0.0, 0.0)).unwrap());
    let v = Vec3::new(3.0e38, 1.0, 1.0);
    assert_eq!(error(ScaledShapeSettings::new(far(1.0e30), Vec3::replicate(1.0e15))), "Invalid scale");
    assert_eq!(error(OffsetCenterOfMassShapeSettings::new(v, far(3.0e38))), "Invalid offset");
    assert_eq!(error(RotatedTranslatedShapeSettings::new(v, Quat::identity(), far(3.0e38))), "Invalid position");

    // Also when the child comes after the values
    let scaled = ScaledShape::new(far(1.0), Vec3::replicate(1.0e15)).unwrap().into();
    let offset = OffsetCenterOfMassShape::new(far(1.0), v).unwrap().into();
    for (shape, child) in [(scaled, far(1.0e30)), (offset, far(3.0e38))] {
        let mut data = Vec::new();
        Shape::save_binary_state(&shape, &mut data).unwrap();
        let mut restored = Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut &data[..])).unwrap();
        assert!(restored.restore_sub_shape_state(&[Some(child)]).is_err());
    }
}

/// A decorator needs exactly one child.
#[test]
fn the_child_must_exist() {
    let shape = decorate(cube());
    for children in [&[][..], &[None], &[Some(cube()), Some(cube())]] {
        let mut data = Vec::new();
        shape.save_binary_state(&mut data).unwrap();
        let mut restored = Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut &data[..])).unwrap();
        // Without a child it is as an empty shape
        query(&restored);
        assert!(restored.restore_sub_shape_state(children).is_err());
    }
}

/// `settings` in `depth - 1` others.
fn chain(depth: u32) -> Arc<dyn ShapeSettings> {
    let sphere: Arc<dyn ShapeSettings> = Arc::new(SphereShapeSettings::new(1.0, None));
    (1..depth).fold(sphere, |inner, _| Arc::new(OffsetCenterOfMassShapeSettings::new(Vec3::axis_x(), inner)))
}

#[test]
fn the_depth_has_a_limit() {
    let shape = chain(100).create().unwrap();
    assert_eq!(shape.get_depth(), 100);
    assert_eq!(shape.get_center_of_mass(), Vec3::new(99.0, 0.0, 0.0));
    assert_eq!(restore(&save(&shape)).unwrap().unwrap().get_depth(), 100);
    let too_deep = "Too many shapes in shapes";
    assert_eq!(ScaledShape::new(shape.clone(), Vec3::one()).err().unwrap().to_string(), too_deep);
    assert_eq!(error(ScaledShapeSettings::new(shape, Vec3::one())), too_deep);
    // Without a limit the longest one uses all of the stack
    for depth in [101, 102, 103, 5_000] {
        assert_eq!(chain(depth).create().unwrap_err().to_string(), too_deep, "{depth}");
    }
    // The limit is for each call
    assert!(chain(100).create().is_ok());
}
