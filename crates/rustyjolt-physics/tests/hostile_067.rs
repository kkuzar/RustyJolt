// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Bad input for the queries of height fields: changed bytes and values that are not numbers must not panic or hang.

use rustyjolt_geometry::AABox;
use rustyjolt_math::{Float3, Mat44, Quat, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{Factory, StreamIn};

fn field() -> Shape {
    let mut samples: Vec<f32> = (0..100).map(|i| ((i * 7) % 11) as f32 * 0.1).collect();
    samples[23] = HeightFieldShape::NO_COLLISION_VALUE;
    let settings = HeightFieldShapeSettings {
        height_samples: samples,
        sample_count: 10,
        block_size: 2,
        bits_per_sample: 5,
        ..Default::default()
    };
    settings.create().unwrap()
}

/// Runs every query with a shape around `at`.
fn query(shape: &Shape, at: Vec3, size: f32, scale: Vec3) {
    let ray = RayCast { origin: at, direction: Vec3::new(size, -20.0, size) };
    shape.cast_ray(&ray, SubShapeIDCreator::default(), &mut RayCastResult::default());
    let mut rays = AllHitCollisionCollector::<RayCastResult, _>::default();
    let settings = RayCastSettings::default();
    shape.cast_ray_all(&ray, &settings, SubShapeIDCreator::default(), &mut rays, ShapeFilterArg::default());

    let transform = Mat44::translation(at);
    for convex in [
        Shape::from(SphereShape::new(2.0, None).unwrap()),
        BoxShape::new(Vec3::replicate(2.0), 0.05, None).unwrap().into(),
    ] {
        let (one, id) = (Vec3::one(), SubShapeIDCreator::default());
        let mut hits = AllHitCollisionCollector::<CollideShapeResult, _>::default();
        CollisionDispatch::collide_shape_vs_shape(
            &convex,
            shape,
            one,
            scale,
            &transform,
            &Mat44::identity(),
            id,
            id,
            &CollideShapeSettings { max_separation_distance: size, ..Default::default() },
            &mut hits,
            ShapeFilterArg::default(),
        );
        let mut casts = AllHitCollisionCollector::<ShapeCastResult, _>::default();
        CollisionDispatch::cast_shape_vs_shape_local_space(
            &ShapeCast::new(&convex, one, transform, ray.direction),
            &ShapeCastSettings::default(),
            shape,
            scale,
            ShapeFilterArg::default(),
            &Mat44::identity(),
            id,
            id,
            &mut casts,
        );
    }

    let mut vertices = [CollideSoftBodyVertex {
        position: at,
        inv_mass: 1.0,
        collision_plane: Default::default(),
        largest_penetration: -f32::MAX,
        colliding_shape_index: -1,
    }];
    shape.collide_soft_body_vertices(Mat44::identity(), scale, &mut vertices, 0);

    let bounds = AABox::new(at - Vec3::replicate(size), at + Vec3::replicate(size));
    let mut context = shape.get_triangles_start(&bounds, Vec3::zero(), Quat::identity(), scale);
    let mut out = [Float3::default(); 3 * Shape::GET_TRIANGLES_MIN_TRIANGLES_REQUESTED];
    let mut total = 0;
    loop {
        let count = context.get_triangles_next(Shape::GET_TRIANGLES_MIN_TRIANGLES_REQUESTED, &mut out, None);
        if count == 0 {
            break;
        }
        total += count;
        assert!(total <= 100_000);
    }
}

#[test]
fn changed_bytes() {
    let mut bytes = Vec::new();
    field().save_binary_state(&mut bytes).unwrap();
    for i in 0..bytes.len() {
        for flip in [0x01, 0x80, 0xff] {
            let mut changed = bytes.clone();
            changed[i] ^= flip;
            let factory = Factory::new();
            let mut reader = &changed[..];
            let Ok(restored) = Shape::restore_from_binary_state(&mut StreamIn::new(&mut reader, &factory)) else {
                continue;
            };
            let Some(height_field) = restored.as_height_field() else { continue };
            // A restored count can be huge without data: only the queries of small fields end soon
            if height_field.get_sample_count() <= 64 {
                query(&restored, Vec3::new(4.0, 3.0, 4.0), 10.0, Vec3::one());
            }
        }
    }
}

#[test]
fn bad_values() {
    let shape = field();
    for bad in [f32::NAN, f32::INFINITY, -f32::MAX] {
        query(&shape, Vec3::new(bad, 3.0, 4.0), 10.0, Vec3::one());
        query(&shape, Vec3::new(4.0, 3.0, 4.0), bad, Vec3::one());
        query(&shape, Vec3::new(4.0, 3.0, 4.0), 10.0, Vec3::new(1.0, bad, 1.0));
    }
}
