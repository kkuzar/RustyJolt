// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::Vec3;
use rustyjolt_physics::*;

/// Probe directions in the direction of the faces.
fn cube_probes() -> [Vec3; 6] {
    [
        Vec3::new(-1.0, 0.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, -1.0),
        Vec3::new(0.0, 0.0, 1.0),
    ]
}

fn num_hits(shape: &Shape, position: Vec3) -> usize {
    let mut collector = AllHitCollisionCollector::default();
    let point = position - shape.get_center_of_mass();
    shape.collide_point(point, SubShapeIDCreator::default(), &mut collector, ShapeFilterArg::default());
    collector.hits.len()
}

/// Tests points just inside and just outside of a shape with this half size.
fn test_probes(shape: &Shape, half_size: Vec3) {
    // Hits
    for probe in [Vec3::zero()].into_iter().chain(cube_probes()) {
        assert_eq!(num_hits(shape, 0.99 * half_size * probe), 1);
    }

    // Misses
    for probe in cube_probes() {
        assert_eq!(num_hits(shape, 1.01 * half_size * probe), 0);
    }
}

// CPP: CollidePointTests::TestCollidePointVsBox
#[test]
fn collide_point_vs_box() {
    let half_box_size = Vec3::new(0.1, 0.2, 0.3);
    test_probes(&BoxShape::new(half_box_size, DEFAULT_CONVEX_RADIUS, None).unwrap().into(), half_box_size);
}

// CPP: CollidePointTests::TestCollidePointVsSphere
#[test]
fn collide_point_vs_sphere() {
    let radius = 0.1;
    test_probes(&SphereShape::new(radius, None).unwrap().into(), Vec3::replicate(radius));
}
