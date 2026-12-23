// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Bad input for the queries of height fields: changed bytes and values that are not numbers must not panic or hang.

use rustyjolt_geometry::AABox;
use rustyjolt_math::{Float3, Mat44, Quat, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{Factory, StreamIn};
use std::cell::Cell;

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

/// 8 by 8 samples in blocks of 2: the ground is at 1, one far corner at 0, and the columns from `step` on are at 3.
fn stepped(step: usize) -> Shape {
    let mut samples: Vec<f32> = (0..64).map(|i| if i % 8 >= step { 3.0 } else { 1.0 }).collect();
    samples[56] = 0.0;
    let settings = HeightFieldShapeSettings {
        height_samples: samples,
        sample_count: 8,
        block_size: 2,
        bits_per_sample: 8,
        ..Default::default()
    };
    settings.create().unwrap()
}

/// The shape with wrong ranges in the first grid: the half from x = 4 on says that it is flat at the height 0.
fn lowered(shape: &Shape) -> Shape {
    let mut bytes = Vec::new();
    shape.save_binary_state(&mut bytes).unwrap();
    // The buffer is last: 5 range blocks, 64 samples and 2 bytes, 147 bits of edges and 1 byte
    let root = bytes.len() - (5 * 16 + 66 + 20);
    for entry in [1, 3] {
        for value in [entry, 4 + entry] {
            bytes[root + 2 * value..][..2].fill(0);
        }
    }
    let factory = Factory::new();
    let mut reader = &bytes[..];
    Shape::restore_from_binary_state(&mut StreamIn::new(&mut reader, &factory)).unwrap()
}

/// The fraction of the closest hit of a convex shape that goes down from `start`.
fn cast_down(shape: &Shape, convex: &Shape, start: Vec3, extra_convex_radius: f32) -> f32 {
    let mut hit = ClosestHitCollisionCollector::<ShapeCastResult, _>::default();
    CollisionDispatch::cast_shape_vs_shape_local_space(
        &ShapeCast::new(convex, Vec3::one(), Mat44::translation(start), Vec3::new(0.0, -20.0, 0.0)),
        &ShapeCastSettings { extra_convex_radius, ..Default::default() },
        shape,
        Vec3::one(),
        ShapeFilterArg::default(),
        &Mat44::identity(),
        SubShapeIDCreator::default(),
        SubShapeIDCreator::default(),
        &mut hit,
    );
    hit.hit.unwrap().fraction
}

/// C++ does not look at a range that is farther than the hit it has, so wrong ranges show which ones the walk skips.
#[test]
fn a_query_skips_a_range_that_is_farther_than_the_hit() {
    let right = stepped(5);
    let wrong = lowered(&right);
    let sphere = Shape::from(SphereShape::new(2.5, None).unwrap());
    let cube: Shape = BoxShape::new(Vec3::replicate(2.5), 0.05, None).unwrap().into();
    for convex in [&sphere, &cube] {
        let start = Vec3::new(2.6, 10.0, 2.0);
        assert!(cast_down(&right, convex, start, 0.0) < cast_down(&wrong, convex, start, 0.0));
    }

    // The same for the closest triangle of a vertex of a soft body
    let penetration = |shape: &Shape| {
        let mut vertices = [CollideSoftBodyVertex {
            position: Vec3::new(3.0, 3.5, 2.0),
            inv_mass: 1.0,
            collision_plane: Default::default(),
            largest_penetration: -f32::MAX,
            colliding_shape_index: -1,
        }];
        shape.collide_soft_body_vertices(Mat44::identity(), Vec3::one(), &mut vertices, 0);
        vertices[0].largest_penetration
    };
    assert!(penetration(&right) > penetration(&wrong));
}

/// The extra radius of a cast makes the walk look beside the box of the shape too.
#[test]
fn extra_convex_radius_reaches_the_next_blocks() {
    let shape = stepped(7);
    let cube: Shape = BoxShape::new(Vec3::one(), 0.05, None).unwrap().into();
    let start = Vec3::new(3.9, 10.0, 2.0);
    // With the radius the cube is on the ground at the fraction 0.3, but it meets the slope beside it first
    assert!(cast_down(&shape, &cube, start, 2.0) < 0.295);
}

/// Counts the reads of the early out fraction. It stops the query with the first hit when `stop` is set.
struct Counting {
    calls: Cell<u32>,
    fraction: f32,
    stop: bool,
}

impl<R, T: CollisionCollectorTraits> CollisionCollector<R, T> for Counting {
    fn get_early_out_fraction(&self) -> f32 {
        self.calls.set(self.calls.get() + 1);
        self.fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.fraction = fraction;
    }

    fn set_context(&mut self, _context: Option<&TransformedShape>) {}

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    fn add_hit(&mut self, _result: &R) {
        if self.stop {
            CollisionCollector::<R, T>::force_early_out(self);
        }
    }
}

/// The reads of a ray, of a collision and of a cast of a sphere and of a box.
fn reads(stop: bool) -> [u32; 5] {
    let shape = stepped(5);
    let id = SubShapeIDCreator::default();
    let (one, start) = (Vec3::one(), Mat44::translation(Vec3::new(2.6, 2.0, 2.0)));
    let direction = Vec3::new(3.0, -4.0, 1.0);

    fn counting<T: CollisionCollectorTraits>(stop: bool) -> Counting {
        Counting { calls: Cell::new(0), fraction: T::INITIAL_EARLY_OUT_FRACTION, stop }
    }
    let mut ray = counting::<CollisionCollectorTraitsCastRay>(stop);
    shape.cast_ray_all(
        &RayCast { origin: Vec3::new(0.3, 6.0, 1.7), direction: Vec3::new(8.0, -8.0, 3.0) },
        &RayCastSettings::default(),
        id,
        &mut ray,
        ShapeFilterArg::default(),
    );
    let mut counts = vec![ray.calls.get()];
    for convex in [
        Shape::from(SphereShape::new(2.0, None).unwrap()),
        BoxShape::new(Vec3::replicate(2.0), 0.05, None).unwrap().into(),
    ] {
        let mut hits = counting::<CollisionCollectorTraitsCollideShape>(stop);
        CollisionDispatch::collide_shape_vs_shape(
            &convex,
            &shape,
            one,
            one,
            &start,
            &Mat44::identity(),
            id,
            id,
            &CollideShapeSettings::default(),
            &mut hits,
            ShapeFilterArg::default(),
        );
        let mut casts = counting::<CollisionCollectorTraitsCastShape>(stop);
        CollisionDispatch::cast_shape_vs_shape_local_space(
            &ShapeCast::new(&convex, one, Mat44::translation(Vec3::new(1.0, 8.0, 2.0)), direction * 4.0),
            &ShapeCastSettings::default(),
            &shape,
            one,
            ShapeFilterArg::default(),
            &Mat44::identity(),
            id,
            id,
            &mut casts,
        );
        counts.extend([hits.calls.get(), casts.calls.get()]);
    }
    counts.try_into().unwrap()
}

/// The early outs change only the cost of a query, so their reads of the fraction are counted.
#[test]
fn a_query_reads_the_early_out_fraction_as_often_as_before() {
    assert_eq!(reads(false), [12, 78, 184, 113, 184]);
    assert_eq!(reads(true), [12, 5, 10, 5, 10]);
}
