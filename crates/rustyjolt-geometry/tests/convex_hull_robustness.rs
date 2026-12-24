// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++ reads outside of its arrays or never stops for some of these inputs. Rust must return a hull or an error.

use rustyjolt_geometry::{ConvexHullBuilder, ConvexHullError};
use rustyjolt_math::{Vec3, cos, sin};
use rustyjolt_testkit::Random;

/// Special values, of which each cloud uses a few.
const SPECIAL: [f32; 22] = [
    0.0,
    -0.0,
    1.0,
    -1.0,
    0.5,
    1.0 + f32::EPSILON,
    1.0e-3,
    -1.0e-3,
    1.0e-7,
    1.0e-20,
    1.0e-45,
    f32::MIN_POSITIVE,
    1.0e3,
    -1.0e6,
    1.0e9,
    -1.0e10,
    1.0e19,
    f32::MAX,
    f32::MIN,
    f32::INFINITY,
    f32::NEG_INFINITY,
    f32::NAN,
];

#[test]
fn any_input_gives_a_hull_or_an_error() {
    let mut random = Random::new(1);
    let mut below = |n: usize| random.bits() as usize % n;
    for _ in 0..50_000 {
        // Without the last values of SPECIAL the input is finite
        let num_special = [6, 14, 16, 19, 22][below(5)];
        let values: Vec<_> = (0..1 + below(6)).map(|_| SPECIAL[below(num_special)]).collect();
        let scale = Vec3::new(values[below(values.len())], 1.0, [1.0, 1.0e-3, 1.0e-6, 1.0e3][below(4)]);
        let special_in = 1 + below(8);
        let count = below(60);
        let mut coordinate = || {
            if below(special_in) == 0 {
                values[below(values.len())]
            } else {
                below(1 << 20) as f32 * (1.0 / 1_048_576.0)
            }
        };
        let mut positions = Vec::new();
        for _ in 0..count {
            positions.push(Vec3::new(coordinate(), coordinate(), coordinate()) * scale);
        }
        let (max_vertices, tolerance) =
            ([usize::MAX, 10][below(2)], [1.0e-3, 0.0, 1.0, f32::NAN, f32::INFINITY][below(5)]);

        let mut builder = ConvexHullBuilder::new(&positions);
        let result = builder.initialize(max_vertices, tolerance);
        assert!(result.is_err() || builder.get_faces().len() >= 2);
        assert!(builder.get_num_vertices_used() <= positions.len());
        builder.determine_max_error();
        builder.get_center_of_mass_and_volume();
    }
}

/// Prisms with many sides and points on the caps, moved a little: many triangles merge into faces with many edges.
#[test]
fn faces_with_many_edges() {
    let mut random = Random::new(2);
    let (mut most_edges, mut num_hulls) = (0, 0);
    for i in 0..5_000 {
        let sides = 3 + random.bits() % 62;
        let noise = [0.0, 1.0e-7, 1.0e-6, 1.0e-5, 1.0e-3][i % 5];
        let height = [1.0, 1.0e-2, 1.0e-5][i % 3];
        let mut positions = Vec::new();
        for k in 0..2 * sides + 20 {
            let angle = std::f32::consts::TAU * (k / 2) as f32 / sides as f32;
            let radius = if k < 2 * sides { 1.0 } else { 0.5 };
            let y = [0.0, height][k as usize % 2];
            let mut moved = |v: f32| v + noise * random.range(-1.0, 1.0);
            let (x, z) = (moved(radius * cos(angle)), moved(radius * sin(angle)));
            positions.push(Vec3::new(x, moved(y), z));
        }
        let mut builder = ConvexHullBuilder::new(&positions);
        if builder.initialize(usize::MAX, [1.0e-3, 0.0][i % 2]).is_ok() {
            num_hulls += 1;
            most_edges = builder.get_faces().iter().map(|f| f.indices.len()).fold(most_edges, usize::max);
            assert!(builder.get_faces().iter().all(|f| f.indices.len() >= 3));
        }
    }
    println!("{num_hulls} hulls, a face with {most_edges} edges");
    assert!(num_hulls > 2_500 && most_edges >= 50);
}

#[test]
fn no_usable_point_is_degenerate() {
    for v in [f32::NAN, f32::INFINITY] {
        assert_eq!(
            ConvexHullBuilder::new(&[Vec3::replicate(v); 5]).initialize(usize::MAX, 0.0),
            Err(ConvexHullError::Degenerate)
        );
    }
}

/// C++ crashes or never stops for both inputs: rounding errors make a face its own neighbour, or two faces touch each
/// other at an edge and also at a vertex, after which C++ uses a deleted edge.
#[test]
fn inconsistent_faces_are_an_error() {
    let own_neighbour = [
        [4197.599, -5379.4624, 4176.3076],
        [-2103.0552, 2687.7317, -2086.4495],
        [-3151.1782, 4033.2253, -3131.0015],
        [-6.809249, -3.2925189, 2.606732],
        [-1053.23, 1343.0671, -1042.5415],
        [3147.7734, -4034.7737, 3132.4314],
        [3147.7734, -4034.8228, 3132.3682],
    ];
    let touching = [
        [0.0084, -1.8e-5, -0.0001],
        [-0.0084, 1e-5, 0.0001],
        [0.0095, 8.9999994e-5, 1.3999999e-5],
        [0.006, 2e-6, -9.2999995e-5],
        [-0.0095999995, -3.8e-5, 2e-5],
        [-0.0046, -3.6999998e-5, -9.5999996e-5],
        [0.0011999999, 0.0001, -8.8e-5],
        [-0.0044, -9.4999996e-5, 6.2e-5],
        [0.0085, 3.3e-5, 9.7000004e-5],
        [0.01, -2.5999998e-5, -5.6999997e-5],
        [0.0082, -9.9e-5, 9.9e-5],
        [0.0056, 3.9e-5, -8.8999994e-5],
        [0.0002, 9.2e-5, 9.2e-5],
    ];
    for positions in [&own_neighbour[..], &touching] {
        let positions: Vec<_> = positions.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect();
        assert_eq!(
            ConvexHullBuilder::new(&positions).initialize(usize::MAX, 1.0e-5),
            Err(ConvexHullError::TooFewFaces)
        );
    }
}
