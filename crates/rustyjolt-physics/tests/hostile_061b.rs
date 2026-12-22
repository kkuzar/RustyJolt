// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Saved triangles that are wrong, or that someone made to do harm.

use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{Float3, Mat44, Quat, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;

/// The type, the user data, the density, three vertices and the convex radius.
const VERTICES: usize = 1 + 8 + 4;
const RADIUS: usize = VERTICES + 9 * 4;

fn triangle() -> Vec<u8> {
    let (v1, v2, v3) = (Vec3::zero(), Vec3::axis_z(), Vec3::axis_x());
    let mut data = Vec::new();
    Shape::from(TriangleShape::new(v1, v2, v3, 0.1, None).unwrap()).save_binary_state(&mut data).unwrap();
    assert_eq!(data.len(), RADIUS + 4);
    data
}

fn restore(mut data: &[u8]) -> std::io::Result<Shape> {
    Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut data))
}

/// Calls all queries, in a release build also with a path that is not of this shape; a debug build asserts, as C++.
fn query(shape: &Shape) {
    let (zero, one, identity) = (Vec3::zero(), Vec3::one(), Mat44::identity());
    let filter = ShapeFilterArg::default();
    let wrong = (!cfg!(debug_assertions)).then(|| SubShapeIDCreator::default().push_id(5, 7));
    for id in [SubShapeIDCreator::default()].into_iter().chain(wrong) {
        shape.get_material(id.get_id());
        shape.get_surface_normal(id.get_id(), zero);
        shape.get_sub_shape_user_data(id.get_id());
        shape.get_supporting_face(id.get_id(), one, one, identity, &mut Face::default());
        shape.get_leaf_shape(id.get_id()).unwrap();
        shape.get_sub_shape_transformed_shape(id.get_id(), zero, Quat::identity(), one);
    }
    shape.get_local_bounds();
    shape.get_world_space_bounds(identity, one);
    shape.get_mass_properties();
    shape.get_submerged_volume(identity, one, &Plane::new(Vec3::axis_y(), 0.0));
    shape.make_scale_valid(zero);

    let id = SubShapeIDCreator::default();
    let ray = RayCast { origin: one, direction: -2.0 * one };
    shape.cast_ray(&ray, id, &mut RayCastResult::default());
    shape.cast_ray_all(&ray, &RayCastSettings::default(), id, &mut AllHitCollisionCollector::default(), filter);
    shape.collide_point(zero, id, &mut AllHitCollisionCollector::default(), filter);
    let mut vertices = [CollideSoftBodyVertex { position: one, inv_mass: 1.0, ..Default::default() }];
    shape.collide_soft_body_vertices(identity, one, &mut vertices, 0);
    let mut out = [Float3::new(0.0, 0.0, 0.0); 96];
    let mut context = shape.get_triangles_start(&AABox::biggest(), zero, Quat::identity(), one);
    assert_eq!(context.get_triangles_next(32, &mut out, None), 1);

    for other in [
        SphereShape::new(0.5, None).unwrap().into(),
        BoxShape::new(one, 0.05, None).unwrap().into(),
        TriangleShape::new(-one, one, Vec3::axis_x(), 0.0, None).unwrap().into(),
    ] {
        for (shape1, shape2) in [(shape, &other), (&other, shape)] {
            CollisionDispatch::collide_shape_vs_shape(
                shape1,
                shape2,
                one,
                one,
                &identity,
                &identity,
                id,
                id,
                &CollideShapeSettings::default(),
                &mut AllHitCollisionCollector::default(),
                filter,
            );
            CollisionDispatch::cast_shape_vs_shape_local_space(
                &ShapeCast::new(shape1, one, Mat44::translation(-one), 2.0 * one),
                &ShapeCastSettings { return_deepest_point: true, ..Default::default() },
                shape2,
                one,
                filter,
                &identity,
                id,
                id,
                &mut AllHitCollisionCollector::default(),
            );
        }
    }
}

#[test]
fn a_file_that_ends_too_early_is_an_error() {
    let data = triangle();
    query(&restore(&data).unwrap());
    for length in 0..data.len() {
        assert_eq!(restore(&data[..length]).unwrap_err().kind(), std::io::ErrorKind::UnexpectedEof, "{length}");
    }
}

#[test]
fn wrong_bytes_give_an_error_or_a_shape_that_answers() {
    let data = triangle();
    for at in 1..data.len() {
        for value in 0..=255 {
            let mut data = data.clone();
            data[at] = value;
            if let Ok(shape) = restore(&data) {
                query(&shape);
            }
        }
    }
}

#[test]
fn values_that_are_not_numbers_are_errors() {
    let with = |at: usize, value: f32| {
        let mut data = triangle();
        data[at..at + 4].copy_from_slice(&value.to_le_bytes());
        restore(&data).map(drop).map_err(|e| e.to_string())
    };
    for i in 0..9 {
        assert_eq!(with(VERTICES + 4 * i, f32::NAN), Err("Invalid vertex".into()));
    }
    for radius in [f32::NAN, -0.1, f32::NEG_INFINITY] {
        assert_eq!(with(RADIUS, radius), Err("Invalid convex radius".into()));
        let settings = TriangleShapeSettings::new(Vec3::zero(), Vec3::axis_x(), Vec3::axis_y(), radius, None);
        assert_eq!(settings.create().unwrap_err().to_string(), "Invalid convex radius");
    }
    assert_eq!(with(RADIUS, -0.0), Ok(()));
}
