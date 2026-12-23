// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::*;

// CPP: CollidePointTests::TestCollidePointVsConvexHull
#[test]
fn collide_point_vs_convex_hull() {
    let half_box_size = Vec3::new(0.1, 0.2, 0.3);
    let offset = Vec3::new(10.0, 11.0, 12.0);

    let points = cube_vertices().map(|v| offset + v * half_box_size).into();
    let shape = ConvexHullShapeSettings { points, ..Default::default() }.create().unwrap();

    // Hits
    for probe in [Vec3::zero()].into_iter().chain(cube_probes()) {
        assert_eq!(num_hits(&shape, offset + 0.99 * half_box_size * probe), 1);
    }

    // Misses
    for probe in cube_probes() {
        assert_eq!(num_hits(&shape, offset + 1.01 * half_box_size * probe), 0);
    }
}
