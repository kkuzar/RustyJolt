// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::Hash;
use rustyjolt_geometry::*;
use rustyjolt_math::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::array::from_fn;

/// Reads the types of `Oracle.h` and `GeomPrimitives.cpp`.
trait Read {
    fn v3(&mut self) -> Vec3;
    fn v4(&mut self) -> Vec4;
    fn d3(&mut self) -> DVec3;
    fn aabox(&mut self) -> AABox;
    fn plane(&mut self) -> Plane;
    fn sphere(&mut self) -> Sphere;
    fn vertices(&mut self) -> [Float3; 4];
    fn indexed_triangle(&mut self) -> IndexedTriangle;
    /// `In::Transform`
    fn transform(&mut self) -> Mat44;
}

impl Read for In<'_> {
    fn v3(&mut self) -> Vec3 {
        let [x, y, z] = self.f32s();
        Vec3::new(x, y, z)
    }

    fn v4(&mut self) -> Vec4 {
        let [x, y, z, w] = self.f32s();
        Vec4::new(x, y, z, w)
    }

    fn d3(&mut self) -> DVec3 {
        let [x, y, z] = self.f64s();
        DVec3::new(x, y, z)
    }

    fn aabox(&mut self) -> AABox {
        AABox::new(self.v3(), self.v3())
    }

    fn plane(&mut self) -> Plane {
        self.v4().into()
    }

    fn sphere(&mut self) -> Sphere {
        Sphere::new(self.v3(), self.f32())
    }

    fn vertices(&mut self) -> [Float3; 4] {
        from_fn(|_| self.v3().store_float3())
    }

    fn indexed_triangle(&mut self) -> IndexedTriangle {
        let [a, b, c, material_index, user_data] = self.u32s();
        IndexedTriangle::new(a, b, c, material_index, user_data)
    }

    fn transform(&mut self) -> Mat44 {
        let q = self.v4().into();
        Mat44::rotation_translation(q, self.v3())
    }
}

/// Writes a value as `sPush` does.
trait Put {
    fn put(self, o: &mut Out);
}

/// `put!(o, a, b)` is `o(a, b)` of the oracle.
macro_rules! put {
    ($o:expr, $($v:expr),+ $(,)?) => {{ $($v.put($o);)+ }};
}

macro_rules! impl_put {
    ($($T:ty: |$v:ident, $o:ident| $put:expr),+ $(,)?) => {$(
        impl Put for $T {
            fn put(self, $o: &mut Out) {
                let $v = self;
                $put;
            }
        }
    )+};
}

impl_put! {
    bool: |v, o| o.bool(v),
    f32: |v, o| o.f32(v),
    u64: |v, o| o.u64(v),
    Vec3: |v, o| o.f32s(&[v[0], v[1], v[2]]),
    [Vec3; 4]: |v, o| v.into_iter().for_each(|v| v.put(o)),
    AABox: |v, o| put!(o, v.min, v.max),
    Plane: |v, o| put!(o, v.get_normal(), v.store_float4().w),
    Sphere: |v, o| put!(o, v.get_center(), v.get_radius()),
    IndexedTriangle: |v, o| {
        o.u32s(&v.idx);
        o.u32s(&[v.material_index, v.user_data]);
    },
}

/// `v` after `change`.
fn with<T: Copy>(v: T, change: impl Fn(&mut T)) -> T {
    let mut v = v;
    change(&mut v);
    v
}

#[test]
fn aabox() {
    let g = Golden::load("geom.aabox");
    g.check("construct", |i, o| {
        let (a, b, r) = (i.v3(), i.v3(), i.f32());
        put!(o, AABox::default(), AABox::biggest(), AABox::from_two_points(a, b));
        put!(o, AABox::from_center_and_radius(a, r), AABox::new_d(i.d3(), i.d3()));
    });
    g.check("encapsulate", |i, o| {
        let (a, b, p, t) = (i.aabox(), i.aabox(), i.v3(), Triangle::new(i.v3(), i.v3(), i.v3(), 0, 0));
        put!(o, a.intersect(&b), with(a, |a| a.encapsulate(p)));
        put!(o, with(a, |a| a.encapsulate_box(&b)), with(a, |a| a.encapsulate_triangle(&t)));
    });
    g.check("indexed_triangle", |i, o| {
        let (a, v, t) = (i.aabox(), i.vertices(), i.indexed_triangle());
        put!(o, with(a, |a| a.encapsulate_indexed_triangle(&v, &t)), AABox::from_triangle(&v, &t));
    });
    g.check("properties", |i, o| {
        let (a, b) = (i.aabox(), i.aabox());
        put!(o, a.is_valid(), a.get_center(), a.get_extent(), a.get_size(), a.get_surface_area(), a.get_volume());
        put!(o, a == b, a != b);
    });
    g.check("expand", |i, o| {
        let (a, l, v) = (i.aabox(), i.f32(), i.v3());
        put!(o, with(a, |a| a.ensure_minimal_edge_length(l)), with(a, |a| a.expand_by(v)));
    });
    g.check("contains", |i, o| {
        let (a, b, p, d) = (i.aabox(), i.aabox(), i.v3(), i.d3());
        let (c, e) = (a.intersect(&b), with(AABox::new(p, p), |e| e.encapsulate_box(&a)));
        put!(
            o,
            a.contains(p),
            a.contains(d),
            a.contains_box(&b),
            a.contains_box(&c),
            e.contains_box(&a),
            e.contains(p)
        );
        put!(o, a.overlaps(&b), a.overlaps(&c), a.overlaps(&e), AABox::default().overlaps(&a));
    });
    g.check("overlaps_plane", |i, o| put!(o, i.aabox().overlaps_plane(&i.plane())));
    g.check("translate", |i, o| {
        let (a, v, d) = (i.aabox(), i.v3(), i.d3());
        put!(o, with(a, |a| a.translate(v)), with(a, |a| a.translate_d(d)));
    });
    g.check("transformed", |i, o| {
        let (a, m) = (i.aabox(), i.transform());
        let n = Mat44::with_translation(i.v3().into(), i.v3().into(), i.v3().into(), i.v3());
        put!(o, a.transformed(m), a.transformed(n), a.transformed_d(DMat44::from_rotation(m, i.d3())));
    });
    g.check("scaled", |i, o| put!(o, i.aabox().scaled(i.v3())));
    g.check("support", |i, o| {
        let (a, d) = (i.aabox(), i.v3());
        put!(o, a.get_support(d), a.get_supporting_face(d));
    });
    g.check("closest_point", |i, o| {
        let a = i.aabox();
        for p in [i.v3(), i.v3()] {
            put!(o, a.get_closest_point(p), a.get_sq_distance_to(p));
        }
    });
}

#[test]
fn sphere() {
    let g = Golden::load("geom.sphere");
    g.check("support", |i, o| put!(o, i.sphere().get_support(i.v3())));
    g.check("overlaps", |i, o| {
        let a = i.sphere();
        put!(o, a.overlaps(&i.sphere()), a.overlaps_box(&i.aabox()));
    });
    g.check("encapsulate_point", |i, o| {
        let a = i.sphere();
        for p in [i.v3(), i.v3()] {
            put!(o, with(a, |a| a.encapsulate_point(p)));
        }
    });
}

#[test]
fn triangle() {
    let g = Golden::load("geom.triangle");
    g.check("centroid", |i, o| put!(o, Triangle::new(i.v3(), i.v3(), i.v3(), 0, 0).get_centroid()));
    g.check("indexed", |i, o| {
        let (v, a, b) = (i.vertices(), i.indexed_triangle(), i.indexed_triangle());
        put!(o, a == b, a.is_equivalent(&b), a.is_opposite(&b), a.is_degenerate(&v), a.get_centroid(&v));
        put!(o, a.get_hash(), (*a).get_hash(), a.get_lowest_index_first(), with(a, |a| a.rotate()));
    });
}

#[test]
fn plane() {
    let g = Golden::load("geom.plane");
    g.check("construct", |i, o| {
        let (a, b, c, d, f) = (i.v3(), i.v3(), i.v3(), i.d3(), i.f32());
        let mut p = Plane::new(a, f);
        put!(o, p, p.get_normal(), p.get_constant());
        p.set_normal(b);
        put!(o, p);
        p.set_constant(1.0);
        put!(o, p, Plane::from_point_and_normal(a, b), Plane::from_point_and_normal_d(d, b));
        put!(o, Plane::from_points_ccw(a, b, c));
    });
    g.check("transform", |i, o| {
        let p = i.plane();
        put!(o, p.offset(i.f32()), p.get_transformed(i.transform()), p.scaled(i.v3()));
    });
    g.check("distance", |i, o| {
        let (p, v) = (i.plane(), i.v3());
        put!(o, p.signed_distance(v), p.project_point_on_plane(v));
    });
    g.check("intersect", |i, o| {
        let (a, b, c) = (i.plane(), i.plane(), i.plane());
        for third in [c, a] {
            let v = Plane::intersect_planes(&a, &b, &third);
            put!(o, v.is_some(), v.unwrap_or(Vec3::zero()));
        }
    });
}
