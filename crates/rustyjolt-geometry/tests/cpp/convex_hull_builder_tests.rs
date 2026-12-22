// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_geometry::{ConvexHullBuilder, ConvexHullError, ConvexHullResult};
use rustyjolt_math::{JPH_PI, Vec3, cos, sin, std_max};
use rustyjolt_testkit::Random;

const TOLERANCE: f32 = 1.0e-3;

/// Checks that the hull can be built and that no point is further outside of it than `tolerance`.
fn check_max_error(builder: &mut ConvexHullBuilder, tolerance: f32) {
    assert_eq!(builder.initialize(usize::MAX, TOLERANCE), Ok(ConvexHullResult::Success));
    let max = builder.determine_max_error();
    assert!(max.error < std_max(max.coplanar_distance, tolerance), "{max:?}");
}

// CPP: ConvexHullBuilderTest::TestDegenerate
#[test]
fn test_degenerate() {
    // Too few points / coinciding points should be degenerate
    let positions = [
        Vec3::new(1.0, 2.0, 3.0),
        Vec3::new(1.0 + 0.5 * TOLERANCE, 2.0, 3.0),
        Vec3::new(1.0, 2.0 + 0.5 * TOLERANCE, 3.0),
        Vec3::new(1.0, 2.0, 3.0 + 0.5 * TOLERANCE),
    ];
    for (count, error) in [
        (1, ConvexHullError::TooFewPoints),
        (2, ConvexHullError::TooFewPoints),
        (3, ConvexHullError::Degenerate),
        (4, ConvexHullError::Degenerate),
    ] {
        assert_eq!(ConvexHullBuilder::new(&positions[..count]).initialize(usize::MAX, TOLERANCE), Err(error));
    }

    // A line should be degenerate
    let mut positions = Vec::new();
    let mut v = 0.0;
    while v < 1.01 {
        positions.push(Vec3::new(v, 0.0, 0.0));
        v += 0.1;
    }
    assert_eq!(ConvexHullBuilder::new(&positions).initialize(usize::MAX, TOLERANCE), Err(ConvexHullError::Degenerate));
}

// CPP: ConvexHullBuilderTest::Test2DHull
#[test]
fn test_2d_hull() {
    // A triangle
    let positions = [Vec3::new(-1.0, 0.0, -1.0), Vec3::new(1.0, 0.0, -1.0), Vec3::new(-1.0, 0.0, 1.0)];
    let mut builder = ConvexHullBuilder::new(&positions);
    assert_eq!(builder.initialize(usize::MAX, TOLERANCE), Ok(ConvexHullResult::Success));
    assert_eq!(builder.get_num_vertices_used(), 3);
    assert_eq!(builder.get_faces().len(), 2);
    assert!(builder.contains_face(&[0, 1, 2]));
    assert!(builder.contains_face(&[2, 1, 0]));

    // A quad with many interior points
    let mut positions = Vec::new();
    for x in 0..10 {
        for z in 0..10 {
            positions.push(Vec3::new(0.1 * x as f32, 0.0, 1.0 * 0.2 * z as f32));
        }
    }
    let mut builder = ConvexHullBuilder::new(&positions);
    assert_eq!(builder.initialize(usize::MAX, TOLERANCE), Ok(ConvexHullResult::Success));
    assert_eq!(builder.get_num_vertices_used(), 4);
    assert_eq!(builder.get_faces().len(), 2);
    assert!(builder.contains_face(&[0, 9, 99, 90]));
    assert!(builder.contains_face(&[90, 99, 9, 0]));

    // Add disc with many interior points
    let mut positions = Vec::new();
    for r in 0..10 {
        for phi in 0..10 {
            let r = 2.0 * r as f32;
            let phi = 2.0 * JPH_PI * phi as f32 / 10.0;
            positions.push(Vec3::new(r * cos(phi), r * sin(phi), 0.0));
        }
    }
    let mut builder = ConvexHullBuilder::new(&positions);
    assert_eq!(builder.initialize(usize::MAX, TOLERANCE), Ok(ConvexHullResult::Success));
    assert_eq!(builder.get_num_vertices_used(), 10);
    assert_eq!(builder.get_faces().len(), 2);
    assert!(builder.contains_face(&[90, 91, 92, 93, 94, 95, 96, 97, 98, 99]));
    assert!(builder.contains_face(&[99, 98, 97, 96, 95, 94, 93, 92, 91, 90]));
}

// CPP: ConvexHullBuilderTest::Test3DHull
#[test]
fn test_3d_hull() {
    // A cube with lots of interior points
    let mut positions = Vec::new();
    for x in 0..10 {
        for y in 0..10 {
            for z in 0..10 {
                positions.push(Vec3::new(0.1 * x as f32, 1.0 + 0.2 * y as f32, 2.0 * 0.3 * z as f32));
            }
        }
    }
    let mut builder = ConvexHullBuilder::new(&positions);
    assert_eq!(builder.initialize(usize::MAX, TOLERANCE), Ok(ConvexHullResult::Success));
    assert_eq!(builder.get_num_vertices_used(), 8);
    assert_eq!(builder.get_faces().len(), 6);
    assert!(builder.contains_face(&[0, 9, 99, 90]));
    assert!(builder.contains_face(&[0, 90, 990, 900]));
    assert!(builder.contains_face(&[900, 990, 999, 909]));
    assert!(builder.contains_face(&[9, 909, 999, 99]));
    assert!(builder.contains_face(&[90, 99, 999, 990]));
    assert!(builder.contains_face(&[0, 900, 909, 9]));

    // Add sphere with many interior points
    let mut positions = Vec::new();
    for r in 0..10 {
        for phi in 0..10 {
            for theta in 0..10 {
                let r = 2.0 * r as f32;
                let phi = 2.0 * JPH_PI * phi as f32 / 10.0; // [0, 2 PI)
                let theta = JPH_PI * theta as f32 / 9.0; // [0, PI] (inclusive!)
                positions.push(r * Vec3::unit_spherical(theta, phi));
            }
        }
    }
    let mut builder = ConvexHullBuilder::new(&positions);
    // Too many faces, calculate the error instead
    check_max_error(&mut builder, TOLERANCE);
    assert_eq!(builder.get_num_vertices_used(), 82); // The two ends of the sphere have 10 points that have the same position
}

// CPP: ConvexHullBuilderTest::TestRandomHull
#[test]
fn test_random_hull() {
    let mut random = Random::new(0x1ee7_c0de);

    for _ in 0..100 {
        // Define vertex scale
        let start = random.range(0.1, 0.5);
        let end = start + random.range(0.1, 2.0);

        // Define shape scale to make shape less sphere like
        let scale = Vec3::new(random.range(0.1, 1.0), random.range(0.1, 1.0), random.range(0.1, 1.0));

        // Add some random points
        let mut positions = Vec::new();
        for _ in 0..100 {
            // Add random point
            let p1 = random.range(start, end) * Vec3::random(|| random.bits()) * scale;
            positions.push(p1);

            // Point close to p1
            let p2 = p1 + TOLERANCE * random.range(0.0, 2.0) * Vec3::random(|| random.bits());
            positions.push(p2);

            // Point on a line to another point
            let fraction = random.range(0.0, 1.0);
            let p3 = fraction * p1 + (1.0 - fraction) * positions[random.bits() as usize % positions.len()];
            positions.push(p3);

            // Point close to p3
            let p4 = p3 + TOLERANCE * random.range(0.0, 2.0) * Vec3::random(|| random.bits());
            positions.push(p4);
        }

        check_max_error(&mut ConvexHullBuilder::new(&positions), 1.2 * TOLERANCE);
    }
}

// CPP: ConvexHullBuilderTest::TestHullEdgeCases
#[test]
fn test_hull_edge_cases() {
    let positions = [
        vec![
            // A hull with 2 faces that are nearly coplanar
            Vec3::new(-0.020472288, -0.195635557, 0.308015466),
            Vec3::new(0.136248738, 0.633286834, 0.135366619),
            Vec3::new(0.286418647, -0.228475571, 0.308084548),
            Vec3::new(-0.267285109, 1.024676085, 0.308042824),
            Vec3::new(0.396568149, -0.971658647, 0.308055162),
            Vec3::new(0.321081549, -1.024676085, 0.308036327),
            Vec3::new(0.034643859, -0.404506862, 0.308015764),
            Vec3::new(0.189224690, -0.252762139, 0.308060408),
        ],
        vec![
            // Nearly coplanar points
            Vec3::new(0.917345762, 0.157111734, 1.650970459),
            Vec3::new(-0.098074198, 0.157116055, 0.664742708),
            Vec3::new(1.777100325, 0.157112047, 1.238879442),
            Vec3::new(2.114324570, 0.157112464, 0.780688763),
            Vec3::new(1.926570415, 0.157114446, 0.240761161),
            Vec3::new(-1.045998096, 0.157108605, 1.548911095),
            Vec3::new(-1.820045233, 0.157106474, 1.050360918),
            Vec3::new(-1.918573976, 0.157108605, 0.039246202),
            Vec3::new(0.042619467, 0.157113969, -1.405336142),
            Vec3::new(0.575986624, 0.157114401, -1.370834589),
            Vec3::new(1.402592659, 0.157115221, -0.834864557),
            Vec3::new(1.110557318, 0.157113969, -1.336267948),
            Vec3::new(1.689781666, 0.157115355, -0.308773756),
            Vec3::new(2.205337524, 0.157113209, -0.281754494),
            Vec3::new(-1.346967936, 0.157110974, -0.978962541),
            Vec3::new(-1.346967936, 0.157110974, -0.978962541),
            Vec3::new(-2.085033417, 0.157106936, -0.506602883),
            Vec3::new(-0.981224537, 0.157110706, -1.445893764),
            Vec3::new(-0.481085658, 0.157112658, -1.426232934),
            Vec3::new(-0.981224537, 0.157110706, -1.445893764),
        ],
    ];

    for p in &positions {
        check_max_error(&mut ConvexHullBuilder::new(p), 1.2 * TOLERANCE);
    }
}
