// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the results with those of C++, bit by bit. The modules are in `oracle/src/Geom*.cpp`.

#[path = "golden/closest_point.rs"]
mod closest_point;
#[path = "golden/convex.rs"]
mod convex;
#[path = "golden/convex_hull.rs"]
mod convex_hull;
#[path = "golden/primitives.rs"]
mod primitives;
#[path = "golden/triangle_tree.rs"]
mod triangle_tree;

use rustyjolt_math::Vec3;
use rustyjolt_testkit::{In, Out};

fn v3(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
}

fn put(o: &mut Out, v: Vec3) {
    o.f32s(&[v[0], v[1], v[2]]);
}
