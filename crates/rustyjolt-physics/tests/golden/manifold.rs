// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Contact points and internal edges. See `oracle/src/PhysManifold.cpp`.

use crate::{put, vec3};
use rustyjolt_math::Vec3;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::cell::RefCell;

fn face(i: &mut In) -> Face {
    (0..i.u32()).map(|_| vec3(i)).collect()
}

fn put_points(o: &mut Out, points: &[Vec3]) {
    o.u32(points.len() as u32);
    points.iter().for_each(|&p| put(o, p));
}

#[test]
fn manifold() {
    let g = Golden::load("phys.manifold");
    for function in ["prune", "prune_small", "prune_line"] {
        g.check(function, |i, o| {
            let axis = vec3(i);
            if function == "prune" {
                i.u32();
            }
            let (mut p1, mut p2) = (ContactPoints::default(), ContactPoints::default());
            for _ in 0..i.u32() / 2 {
                p1.push(vec3(i));
                p2.push(vec3(i));
            }
            prune_contact_points(axis, &mut p1, &mut p2);
            put_points(o, &p1);
            put_points(o, &p2);
        });
    }
    g.check("faces", |i, o| {
        for _ in 0..8 {
            let (c1, c2, axis, distance, f1, f2) = (vec3(i), vec3(i), vec3(i), i.f32(), face(i), face(i));
            let (mut p1, mut p2) = (ContactPoints::default(), ContactPoints::default());
            manifold_between_two_faces(c1, c2, axis, distance, &f1, &f2, &mut p1, &mut p2);
            if p1.len() <= 32 {
                manifold_between_two_faces(c2, c1, -axis, 10.0, &f2, &f1, &mut p1, &mut p2);
            }
            put_points(o, &p1);
            put_points(o, &p2);
        }
    });
    g.check("faces_edge_on", |i, o| {
        for _ in 0..4 {
            i.f32();
            let (axis, f1, f2) = (vec3(i), face(i), face(i));
            let (mut p1, mut p2) = (ContactPoints::default(), ContactPoints::default());
            let (c1, c2) = (Vec3::replicate(7.0), Vec3::replicate(8.0));
            manifold_between_two_faces(c1, c2, axis, 2.0, &f1, &f2, &mut p1, &mut p2);
            put_points(o, &p1);
            put_points(o, &p2);
        }
    });
}

#[test]
fn edges() {
    use active_edges::{fix_normal, is_edge_active};
    let nan = Vec3::nan();
    let g = Golden::load("phys.active_edges");
    g.check("is_edge_active", |i, o| {
        for _ in 0..8 {
            let (a, b, e, cos) = (vec3(i), vec3(i), vec3(i), i.f32());
            let back = [(0.01 * b - a).normalized(), (0.02 * b - a).normalized()];
            for n in [b, a, -a, (a + 0.01 * b).normalized()].into_iter().chain(back).chain([nan]) {
                o.bool(is_edge_active(a, n, Vec3::zero(), cos));
                o.bool(is_edge_active(a, n, e, cos));
                o.bool(is_edge_active(n, a, -e, cos));
                o.bool(is_edge_active(a, n, a.cross(n), 0.996195));
            }
        }
    });
    g.check("fix_normal", |i, o| {
        for _ in 0..4 {
            let (v0, v1, d, movement, v2) = (vec3(i), vec3(i), vec3(i), vec3(i), vec3(i));
            let (u, v, active) = (i.f32(), i.f32(), i.u32() as u8);
            let triangle_normal = (v1 - v0).cross(v2 - v0);
            let centre = (v0 + v1 + v2) / 3.0;
            let on_edges = [v0 + u * (v1 - v0), v1 + u * (v2 - v1), v2 + u * (v0 - v2)];
            for p in [v0, v1, v2].into_iter().chain(on_edges).chain([centre, centre + v * (v0 - centre), d, nan]) {
                for n in [d, triangle_normal + 0.01 * d, triangle_normal + 0.001 * d, nan] {
                    for m in [Vec3::zero(), movement] {
                        put(o, fix_normal(v0, v1, v2, triangle_normal, active, p, n, m));
                    }
                }
            }
        }
    });
    g.check("fix_normal_epsilon", |i, o| {
        let (v, d, u) = ([vec3(i), vec3(i), vec3(i)], vec3(i), i.f32());
        let triangle_normal = (v[1] - v[0]).cross(v[2] - v[0]);
        for active in 1..7 {
            for (e, epsilon) in (0..3).flat_map(|e| [(e, 0.5e-4), (e, 1.5e-4)]) {
                let (a, ab, ac) = (v[e], v[(e + 1) % 3] - v[e], v[(e + 2) % 3] - v[e]);
                for p in [a + u * ab + epsilon * ac, a + 0.5 * epsilon * (ab + ac)] {
                    put(o, fix_normal(v[0], v[1], v[2], triangle_normal, active, p, d, Vec3::zero()));
                }
            }
        }
    });
}

/// Writes each hit with the state at that moment.
struct LogCollector<'a> {
    out: &'a RefCell<&'a mut Out>,
    early_out_fraction: f32,
    context: Option<TransformedShape>,
}

impl CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> for LogCollector<'_> {
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, context: Option<&TransformedShape>) {
        self.context = context.cloned();
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.context.as_ref()
    }

    fn reset(&mut self) {
        self.early_out_fraction = CollisionCollectorTraitsCollideShape::INITIAL_EARLY_OUT_FRACTION;
        self.out.borrow_mut().u32(1000);
    }

    fn on_body(&mut self, _: BodyRef) {
        self.out.borrow_mut().u32(1001);
    }

    fn on_body_end(&mut self) {
        self.out.borrow_mut().u32(1002);
    }

    fn add_hit(&mut self, hit: &CollideShapeResult) {
        self.out
            .borrow_mut()
            .u32s(&[hit.sub_shape_id2.get_value(), self.context.as_ref().unwrap().body_id.get_index()]);
        if -hit.penetration_depth < self.early_out_fraction {
            self.update_early_out_fraction(-hit.penetration_depth);
        }
    }
}

#[test]
fn internal_edges() {
    let g = Golden::load("phys.internal_edges");
    let hits = |i: &mut In, o: &mut Out| {
        let o = &RefCell::new(o);
        let mut log = LogCollector { out: o, early_out_fraction: 5.0, context: None };
        let mut collector = InternalEdgeRemovingCollector::new(&mut log, i.f32());
        o.borrow_mut().f32(collector.get_early_out_fraction());
        let mut count = 0;
        for _ in 0..i.u32() {
            collector.on_body(Body::fixed_to_world());
            i.u32();
            for _ in 0..i.u32() {
                let body_id = BodyID::new(i.u32());
                collector.set_context(Some(&TransformedShape { body_id, ..Default::default() }));
                collector.add_hit(&CollideShapeResult {
                    shape2_face: face(i),
                    contact_point_on2: vec3(i),
                    penetration_axis: vec3(i),
                    penetration_depth: i.f32(),
                    sub_shape_id1: SubShapeID::from_value(i.u32() / 3),
                    sub_shape_id2: SubShapeID::from_value(count),
                    ..Default::default()
                });
                count += 1;
                o.borrow_mut().f32(collector.get_early_out_fraction());
            }
            let end = i.u32();
            if end == 0 {
                collector.reset();
            }
            if end == 1 {
                collector.flush()
            } else {
                collector.on_body_end()
            }
            o.borrow_mut().f32(collector.get_early_out_fraction());
        }
    };
    ["hits", "limits"].into_iter().for_each(|function| g.check(function, hits));
}
