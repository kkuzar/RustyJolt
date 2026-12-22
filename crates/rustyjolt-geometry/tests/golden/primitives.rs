// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::{Hash, StaticArray, hash_combine};
use rustyjolt_geometry::*;
use rustyjolt_math::*;
use rustyjolt_testkit::{Golden, In, Out, Random};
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
    fn m(&mut self) -> Mat44;
    /// `Boxes`
    fn boxes(&mut self) -> AABox4;
    fn oriented_box(&mut self) -> OrientedBox;
    /// `sPolygon`
    fn polygon(&mut self) -> Vec<Vec3>;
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

    fn m(&mut self) -> Mat44 {
        Mat44::new(self.v4(), self.v4(), self.v4(), self.v4())
    }

    fn boxes(&mut self) -> AABox4 {
        let b: [AABox; 4] = from_fn(|_| self.aabox());
        let v4 = |f: &dyn Fn(&AABox) -> f32| Vec4::new(f(&b[0]), f(&b[1]), f(&b[2]), f(&b[3]));
        AABox4 { min: from_fn(|c| v4(&|b| b.min[c])), max: from_fn(|c| v4(&|b| b.max[c])) }
    }

    fn oriented_box(&mut self) -> OrientedBox {
        OrientedBox::new(self.m(), self.v3())
    }

    fn polygon(&mut self) -> Vec<Vec3> {
        (0..self.u32()).map(|_| self.v3()).collect()
    }
}

type Polygon = StaticArray<Vec3, 128>;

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
    u32: |v, o| o.u32(v),
    usize: |v, o| o.u32(v as u32),
    u64: |v, o| o.u64(v),
    Float2: |v, o| o.f32s(&[v.x, v.y]),
    Vec4: |v, o| o.f32s(&[v[0], v[1], v[2], v[3]]),
    UVec4: |v, o| o.u32s(&v.store_int4()),
    Mat44: |v, o| (0..4).for_each(|c| v.get_column4(c).put(o)),
    AABox4: |v, o| v.min.into_iter().chain(v.max).for_each(|v| v.put(o)),
    OrientedBox: |v, o| put!(o, v.orientation, v.half_extents),
    &Polygon: |v, o| {
        put!(o, v.len());
        v.iter().for_each(|v| v.put(o));
    },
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
    g.check("real", |i, o| {
        let (a, q, d, n) = (i.aabox(), Quat::from(i.v4()), i.d3(), i.v3());
        let t = RVec3::new(d.get_x() as Real, d.get_y() as Real, d.get_z() as Real);
        put!(o, with(a, |a| a.translate_r(t)), a.transformed_r(RMat44::rotation_translation(q, t)));
        put!(o, Plane::from_point_and_normal_r(t, n));
    });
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

#[test]
fn aabox4() {
    let g = Golden::load("geom.aabox4");
    g.check("vs_box", |i, o| put!(o, aabox4_vs_box(&i.aabox(), &i.boxes())));
    g.check("scale", |i, o| put!(o, aabox4_scale(i.v3(), &i.boxes())));
    g.check("enlarge", |i, o| put!(o, aabox4_enlarge_with_extent(i.v3(), &i.boxes())));
    g.check("vs_point", |i, o| {
        let (p, q, b) = (i.v3(), i.v3(), i.boxes());
        put!(o, aabox4_vs_point(p, &b), aabox4_vs_point(q, &b));
    });
    g.check("vs_oriented_box", |i, o| {
        let (a, e, b) = (i.oriented_box(), i.f32(), i.boxes());
        put!(o, aabox4_vs_oriented_box(&a, &b, 1.0e-6), aabox4_vs_oriented_box(&a, &b, e));
    });
    g.check("vs_sphere", |i, o| {
        let (p, q, r, b) = (i.v3(), i.v3(), i.f32(), i.boxes());
        put!(o, aabox4_distance_sq_to_point(p, &b), aabox4_distance_sq_to_point(q, &b));
        put!(o, aabox4_vs_sphere(p, r, &b), aabox4_vs_sphere(q, r, &b));
    });
}

#[test]
fn oriented_box() {
    let g = Golden::load("geom.oriented_box");
    g.check("construct", |i, o| put!(o, OrientedBox::from_box(i.transform(), &i.aabox())));
    g.check("overlaps", |i, o| {
        let (a, b, c, e) = (i.oriented_box(), i.oriented_box(), i.aabox(), i.f32());
        let d = OrientedBox::new(b.orientation, 0.2 * b.half_extents);
        let f = OrientedBox::new(Mat44::translation(b.orientation.get_translation()), a.half_extents);
        put!(o, a.overlaps(&b, 1.0e-6), a.overlaps(&b, e), a.overlaps(&d, 1.0e-6), f.overlaps(&a, 1.0e-6));
        put!(o, a.overlaps_box(&c, 1.0e-6), a.overlaps_box(&c, e), d.overlaps_box(&c, 1.0e-6));
    });
}

#[test]
fn ray() {
    let g = Golden::load("geom.ray");
    g.check("inv_direction", |i, o| {
        let r = RayInvDirection::new(i.v3());
        put!(o, r.inv_direction, r.is_parallel[0], r.is_parallel[1], r.is_parallel[2]);
    });
    g.check("aabox", |i, o| {
        let (p, r, b) = (i.v3(), RayInvDirection::new(i.v3()), i.aabox());
        let (min, max) = ray_aabox_min_max(p, &r, &b);
        put!(o, ray_aabox(p, &r, &b), min, max);
    });
    g.check("aabox_hits", |i, o| {
        let (p, d, b, c) = (i.v3(), i.v3(), i.aabox(), i.f32());
        let r = RayInvDirection::new(d);
        put!(o, ray_aabox_hits(p, &r, &b, c), ray_aabox_hits(p, &r, &b, f32::MAX), ray_aabox_hits_direction(p, d, &b));
    });
    g.check("aabox4", |i, o| put!(o, ray_aabox4(i.v3(), &RayInvDirection::new(i.v3()), &i.boxes())));
    g.check("triangle", |i, o| {
        let [p, d, a, b, c, w, x, y, z] = from_fn(|_| i.v3());
        let e = a + w.get_x() * (b - a) + w.get_y() * (c - a) - p;
        put!(o, ray_triangle(p, d, a, b, c), ray_triangle(p, e, a, b, c), ray_triangle(p, e, a, c, b));
        put!(o, ray_triangle(p, d, x, y, z), ray_triangle(p, a - p, a, b, c));
    });
    g.check("triangle4", |i, o| {
        let (p, d) = (i.v3(), i.v3());
        let v: [[Vec4; 3]; 3] = from_fn(|_| from_fn(|_| i.v4()));
        let w: [[Vec4; 3]; 3] = from_fn(|_| from_fn(|_| i.v4()));
        let sum = [0, 1, 2].map(|c| (v[0][c] + v[1][c] + v[2][c]).get_x());
        let e = (1.0 / 3.0) * Vec3::new(sum[0], sum[1], sum[2]) - p;
        put!(o, ray_triangle4(p, d, &v[0], &v[1], &v[2]), ray_triangle4(p, e, &v[0], &v[1], &v[2]));
        put!(o, ray_triangle4(p, d, &w[0], &w[1], &w[2]));
    });
    g.check("sphere", |i, o| {
        let (p, d, c, r) = (i.v3(), i.v3(), i.v3(), i.f32());
        for d in [d, c - p, p - c, Vec3::zero()] {
            let (n, min, max) = ray_sphere_min_max(p, d, c, r);
            put!(o, ray_sphere(p, d, c, r), n, min, max);
        }
    });
    g.check("cylinder", |i, o| {
        let (p, d, c, h, r) = (i.v3(), i.v3(), i.v3(), i.f32(), i.f32());
        for d in [d, c - p, Vec3::new(0.0, -p.get_y(), 0.0)] {
            for p in [p, 0.2 * p] {
                put!(o, ray_infinite_cylinder(p, d, r), ray_cylinder(p, d, h, r), ray_capsule(p, d, h, r));
            }
        }
    });
}

#[test]
fn clip_poly() {
    let g = Golden::load("geom.clip_poly");
    let result = |f: &dyn Fn(&mut Polygon)| {
        let mut polygon = Polygon::default();
        f(&mut polygon);
        polygon
    };
    g.check("vs_plane", |i, o| {
        let (p, a, n) = (i.polygon(), i.v3(), i.v3());
        for a in [a, Vec3::zero()] {
            put!(o, &result(&|r| clip_poly_vs_plane(&p, a, n, r)));
        }
    });
    g.check("vs_poly", |i, o| {
        let (p, q, d) = (i.polygon(), i.polygon(), i.v3());
        for d in [d, -d] {
            put!(o, &result(&|r| clip_poly_vs_poly(&p, &q, d, r)));
        }
    });
    g.check("vs_edge", |i, o| {
        let (p, a, b, d) = (i.polygon(), i.v3(), i.v3(), i.v3());
        for (a, b) in [(a, b), (Vec3::new(-3.0, 1.0, 0.0), Vec3::new(1.0, 1.0, 0.0))] {
            put!(o, &result(&|r| clip_poly_vs_edge(&p, a, b, d, r)));
        }
    });
    g.check("vs_aabox", |i, o| {
        let (p, a) = (i.polygon(), i.aabox());
        for a in [a, AABox::new(Vec3::new(-1.0, -1.0, -2.0), Vec3::new(1.0, 0.5, 1.0))] {
            put!(o, &result(&|r| clip_poly_vs_aabox(&p, &a, r)));
        }
    });
}

/// `sTriangles` of the oracle.
fn triangles(random: &mut Random, count: u32, kind: usize) -> TriangleList {
    let (grid, jitter) = ([0.25, 2.0e-4, 1.0e-3, 0.0][kind % 4], [0.0, 1.0e-5, 1.0e-4][kind / 4]);
    let vertex = |random: &mut Random| {
        let [x, y, z] = from_fn(|_| {
            let r = random.bits();
            (r % 6) as f32 * grid + ((r >> 8) % 16) as f32 * jitter
        });
        Float3::new(x, y, z)
    };
    (0..count)
        .map(|t| Triangle { v: from_fn(|_| vertex(random)), material_index: t, user_data: random.bits() })
        .collect()
}

#[test]
fn misc() {
    let g = Golden::load("geom.misc");
    g.check("ellipse", |i, o| {
        let [a, b, px, qx, py, qy] = i.f32s();
        let e = Ellipse::new(a, b);
        for p in [Float2::new(px, py), Float2::new(qx, qy)] {
            put!(o, e.is_inside(p), e.get_closest_point(p), e.get_normal(p));
        }
    });
    g.check("expand_bits", |i, o| {
        put!(o, MortonCode::expand_bits(i.f32()), MortonCode::expand_bits(0.0), MortonCode::expand_bits(1.0));
    });
    g.check("morton_code", |i, o| {
        let (a, b, _, p) = (i.v3(), i.v3(), i.v3(), i.v3());
        for p in [p, a, b] {
            put!(o, MortonCode::get_morton_code(p, &AABox::new(a, b)));
        }
    });
    g.check("indexify", |i, o| {
        let (mut random, kind) = (Random::new(i.u32()), i.u32() as usize);
        for count in [0, 1, 2, 3, 10, 30, 100] {
            for distance in [1.0e-4, 0.0, 2.0e-4] {
                let (vertices, indexed) = indexify(&triangles(&mut random, count, kind), distance);
                let mut hash = 0;
                for v in &vertices {
                    [v.x, v.y, v.z].iter().for_each(|c| hash_combine(&mut hash, &c.to_bits()));
                }
                indexed.iter().for_each(|t| hash_combine(&mut hash, &t.get_hash()));
                for t in deindexify(&vertices, &indexed) {
                    t.v.iter().for_each(|v| hash_combine(&mut hash, &v.y.to_bits()));
                    hash_combine(&mut hash, &t.user_data.wrapping_add(t.material_index));
                }
                put!(o, vertices.len(), indexed.len(), hash);
            }
        }
    });
}
