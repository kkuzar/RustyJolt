// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the convex hulls with those of C++, bit by bit. The module is `oracle/src/GeomConvexHull.cpp`.

use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_geometry::{ConvexHullBuilder, ConvexHullBuilder2D, ConvexHullError, ConvexHullResult};
use rustyjolt_math::Vec3;
use rustyjolt_testkit::{Golden, In, Out};

/// The points, the maximum number of vertices and the tolerance.
fn read(i: &mut In) -> (Vec<Vec3>, usize, f32) {
    let (max_vertices, tolerance, count) = (i.u32() as usize, i.f32(), i.u32());
    let points = (0..count).map(|_| i.f32s()).map(|[x, y, z]| Vec3::new(x, y, z)).collect();
    (points, max_vertices, tolerance)
}

/// FNV-1a over 32 bit words.
fn hash(words: impl IntoIterator<Item = u32>) -> u32 {
    words.into_iter().fold(0x811c_9dc5, |hash, v| (hash ^ v).wrapping_mul(0x0100_0193))
}

fn bits(v: Vec3) -> [u32; 3] {
    [v[0], v[1], v[2]].map(|v| if v.is_nan() { 0x7fc0_0000 } else { v.to_bits() })
}

fn index(v: Option<usize>) -> u32 {
    v.map_or(u32::MAX, |v| v as u32)
}

fn build(i: &mut In, o: &mut Out) {
    let (points, max_vertices, tolerance) = read(i);
    let mut builder = ConvexHullBuilder::new(&points);
    let result = builder.initialize(max_vertices, tolerance);
    o.u32(match result {
        Ok(ConvexHullResult::Success) => 0,
        Ok(ConvexHullResult::MaxVerticesReached) => 1,
        Err(ConvexHullError::TooFewPoints) => 2,
        Err(ConvexHullError::TooFewFaces) => 3,
        Err(ConvexHullError::Degenerate) => 4,
    });
    o.u64(hash_bytes(result.map_or_else(|e| e.to_string(), |_| String::new()).as_bytes(), HASH_SEED));
    if result.is_err() {
        return;
    }
    let faces = builder.get_faces();
    o.u32s(&[faces.len() as u32, builder.get_num_vertices_used() as u32]);
    o.u32(hash(faces.iter().flat_map(|f| f.indices.iter().copied().chain([u32::MAX]))));
    o.u32(hash(faces.iter().flat_map(|f| [bits(f.normal), bits(f.centroid)]).flatten()));
    let (center_of_mass, volume) = builder.get_center_of_mass_and_volume();
    o.f32s(&[center_of_mass[0], center_of_mass[1], center_of_mass[2], volume]);
    let max = builder.determine_max_error();
    o.u32(index(max.face));
    o.f32(max.error);
    o.u32(index(max.position_idx));
    o.f32(max.coplanar_distance);
}

#[test]
fn convex_hull() {
    let g = Golden::load("geom.convex_hull");
    for function in [
        "cloud",
        "sphere",
        "large",
        "limit",
        "box",
        "cylinder",
        "coplanar",
        "grid",
        "degenerate",
        "close",
        "scale",
        "touching",
        "coplanar_order",
    ] {
        g.check(function, build);
    }
    g.check("slab", |i, o| (0..4).for_each(|_| build(i, o)));
    g.check("hull_2d", |i, o| {
        let (points, max_vertices, tolerance) = read(i);
        let (result, indices) = ConvexHullBuilder2D::new(&points).initialize(0, 1, 2, max_vertices, tolerance);
        o.u32((result == ConvexHullResult::MaxVerticesReached).into());
        o.u32s(&indices);
    });
}
