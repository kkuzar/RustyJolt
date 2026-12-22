// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{put, v3};
use rustyjolt_geometry::*;
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_testkit::{Golden, In, Out};

/// `Shape` of `GeomConvex.cpp`
enum Shape {
    Sphere(Sphere),
    Box(AABox),
    Triangle(TriangleConvexSupport),
    Point(PointConvexSupport),
    Polygon(Vec<Vec3>),
}

impl Shape {
    fn new(i: &mut In) -> Self {
        i.u32(); // Seed
        let shape_type = i.u32();
        let radius = i.f32();
        let mut points = |n: usize| (0..n).map(|_| v3(i)).collect::<Vec<_>>();
        match shape_type {
            0 => Self::Sphere(Sphere::new(points(1)[0], radius)),
            1 => {
                let p = points(2);
                Self::Box(AABox::new(p[0], p[1]))
            }
            2 => {
                let p = points(3);
                Self::Triangle(TriangleConvexSupport([p[0], p[1], p[2]]))
            }
            3 => Self::Point(PointConvexSupport(points(1)[0])),
            4 => Self::Polygon(points(4)),
            _ => Self::Polygon(points(8)),
        }
    }
}

impl Support for Shape {
    fn get_support(&self, direction: Vec3) -> Vec3 {
        match self {
            Self::Sphere(s) => s.get_support(direction),
            Self::Box(s) => s.get_support(direction),
            Self::Triangle(s) => s.get_support(direction),
            Self::Point(s) => s.get_support(direction),
            Self::Polygon(s) => PolygonConvexSupport(s).get_support(direction),
        }
    }
}

/// `sTransform` of `GeomConvex.cpp`
fn transform(i: &mut In) -> Mat44 {
    match i.u32() {
        0 => Mat44::identity(),
        1 => {
            let [x, y, z] = std::array::from_fn(|_| i.i32() as f32);
            Mat44::translation(0.5 * Vec3::new(x, y, z))
        }
        _ => {
            let [x, y, z, w] = i.f32s();
            Mat44::rotation_translation(Quat::new(x, y, z, w), v3(i))
        }
    }
}

const NUM_CASES: usize = 6;

#[test]
fn gjk() {
    fn simplex(o: &mut Out, gjk: &GJKClosestPoint, pq: bool) {
        let (y, p, q) = gjk.get_closest_points_simplex();
        o.u32(y.len() as u32);
        for i in 0..y.len() {
            put(o, y[i]);
            if pq {
                put(o, p[i]);
                put(o, q[i]);
            }
        }
    }

    fn closest(
        o: &mut Out,
        gjk: &mut GJKClosestPoint,
        a: &impl Support,
        b: &impl Support,
        max_dist_sq: f32,
        v: &mut Vec3,
    ) {
        let (d, pa, pb) = gjk.get_closest_points(a, b, 1.0e-4, max_dist_sq, v);
        o.f32(d);
        put(o, *v);
        simplex(o, gjk, true);
        if d > 0.0 && d < f32::MAX {
            put(o, pa);
            put(o, pb);
        }
    }

    const MAX_LAMBDA: f32 = 1.0 + f32::EPSILON;

    let g = Golden::load("geom.gjk");
    g.check("all", |i, o| {
        let mut gjk = GJKClosestPoint::default();
        for _ in 0..NUM_CASES {
            let (a, b) = (Shape::new(i), Shape::new(i));
            let transformed_b = TransformedConvexObject { transform: transform(i), object: &b };

            let mut v = Vec3::zero();
            o.bool(gjk.intersects(&a, &transformed_b, 1.0e-4, &mut v));
            put(o, v);
            simplex(o, &gjk, false);

            v = v3(i);
            closest(o, &mut gjk, &a, &transformed_b, f32::MAX, &mut v);
            if v.is_near_zero(1.0e-12) {
                v = Vec3::axis_y();
            }
            closest(o, &mut gjk, &a, &transformed_b, 0.25, &mut v);

            let (origin, direction) = (v3(i), v3(i));
            let hit = gjk.cast_ray(origin, direction, 1.0e-4, &b, MAX_LAMBDA);
            o.bool(hit.is_some());
            o.f32(hit.unwrap_or(MAX_LAMBDA));
            if hit.is_some() {
                simplex(o, &gjk, false);
            }

            let start = Mat44::translation(-direction) * transformed_b.transform;
            let hit = gjk.cast_shape(start, direction, 1.0e-4, &b, &a, MAX_LAMBDA);
            o.bool(hit.is_some());
            o.f32(hit.unwrap_or(MAX_LAMBDA));
        }
    });
    g.check("cast_ray_many_steps", |i, o| {
        let (origin, direction, triangle) = (v3(i), v3(i), TriangleConvexSupport([v3(i), v3(i), v3(i)]));
        let hit = GJKClosestPoint::default().cast_ray(origin, direction, 1.0e-4, &triangle, 1.0);
        o.bool(hit.is_some());
        o.f32(hit.unwrap_or(1.0));
    });
}

#[test]
fn epa() {
    fn put_hit(o: &mut Out, hit: Option<(Vec3, Vec3)>, v: Vec3) {
        o.bool(hit.is_some());
        put(o, v);
        if let Some((pa, pb)) = hit {
            put(o, pa);
            put(o, pb);
        }
    }

    let g = Golden::load("geom.epa");
    g.check("penetration", |i, o| {
        let mut epa = EPAPenetrationDepth::default();
        for _ in 0..NUM_CASES {
            let (a, b) = (Shape::new(i), Shape::new(i));
            let transformed_b = TransformedConvexObject { transform: transform(i), object: &b };
            let (radius_a, radius_b) = (0.1 * i.u32() as f32, 0.05 * i.u32() as f32);
            let tolerance = if i.u32() == 0 { 1.0e-4 } else { f32::EPSILON };
            let add_a = AddConvexRadius { object: &a, radius: radius_a };
            let add_b = AddConvexRadius { object: transformed_b, radius: radius_b };

            let mut v = v3(i);
            let status = epa.get_penetration_depth_step_gjk(&a, radius_a, &transformed_b, radius_b, 1.0e-4, &mut v);
            o.u32(match status {
                PenetrationStatus::NotColliding => 0,
                PenetrationStatus::Colliding(..) => 1,
                PenetrationStatus::Indeterminate => 2,
            });
            put(o, v);
            match status {
                PenetrationStatus::NotColliding => (),
                PenetrationStatus::Colliding(pa, pb) => {
                    put(o, pa);
                    put(o, pb);
                }
                PenetrationStatus::Indeterminate => {
                    let hit = epa.get_penetration_depth_step_epa(&add_a, &add_b, tolerance, &mut v);
                    put_hit(o, hit, v);
                }
            }

            v = Vec3::axis_x();
            let hit = epa.get_penetration_depth(
                &a,
                &add_a,
                radius_a,
                &transformed_b,
                &add_b,
                radius_b,
                1.0e-2,
                tolerance,
                &mut v,
            );
            put_hit(o, hit, v);
        }
    });
    g.check("cast_shape", |i, o| {
        let mut epa = EPAPenetrationDepth::default();
        for _ in 0..NUM_CASES {
            let (a, b) = (Shape::new(i), Shape::new(i));
            let mut start = transform(i);
            let direction = v3(i);
            if i.u32() == 0 {
                start.set_translation(start.get_translation() - direction);
            }
            let (radius_a, radius_b) = (0.1 * i.u32() as f32, 0.05 * i.u32() as f32);
            let deepest = i.u32() != 0;

            let max_lambda = 1.0 + f32::EPSILON;
            let hit = epa.cast_shape(start, direction, 1.0e-4, 1.0e-4, &a, &b, radius_a, radius_b, deepest, max_lambda);
            o.bool(hit.is_some());
            if let Some(hit) = hit {
                o.f32(hit.lambda);
                put(o, hit.point_a);
                put(o, hit.point_b);
                put(o, hit.axis);
            }
        }
    });
}
