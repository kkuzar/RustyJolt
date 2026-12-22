// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the results with those of C++, bit by bit. The modules are in `oracle/src/Geom*.cpp`.

use rustyjolt_geometry::*;
use rustyjolt_math::Vec3;
use rustyjolt_testkit::{Golden, In, Out};

fn v3(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
}

/// The points that `sPoints` of the oracle drew.
fn points<const N: usize>(i: &mut In) -> [Vec3; N] {
    i.u32(); // Seed
    std::array::from_fn(|_| v3(i))
}

fn put(o: &mut Out, v: Vec3) {
    o.f32s(&[v[0], v[1], v[2]]);
}

#[test]
fn closest_point() {
    use closest_point::*;

    fn put_closest(o: &mut Out, (v, set): (Vec3, u32)) {
        put(o, v);
        o.u32(set);
    }

    const NUM_CASES: usize = 24;

    let g = Golden::load("geom.closest_point");
    g.check("line", |i, o| {
        for _ in 0..NUM_CASES {
            let [a, b] = points(i);
            let (valid, u, v) = get_bary_centric_coordinates_line(a, b);
            o.bool(valid);
            o.f32s(&[u, v]);
            put_closest(o, get_closest_point_on_line(a, b));
        }
    });
    g.check("triangle", |i, o| {
        for _ in 0..NUM_CASES {
            let [a, b, c] = points(i);
            let (valid, u, v, w) = get_bary_centric_coordinates_triangle(a, b, c);
            o.bool(valid);
            o.f32s(&[u, v, w]);
            put_closest(o, get_closest_point_on_triangle::<false>(a, b, c));
            put_closest(o, get_closest_point_on_triangle::<true>(a, b, c));
        }
    });
    g.check("tetrahedron", |i, o| {
        for _ in 0..NUM_CASES {
            let [a, b, c, d] = points(i);
            put_closest(o, get_closest_point_on_tetrahedron::<false>(a, b, c, d));
            put_closest(o, get_closest_point_on_tetrahedron::<true>(a, b, c, d));
        }
    });
}
