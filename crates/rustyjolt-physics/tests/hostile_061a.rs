// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Convex hulls from wrong files and wrong settings.

use rustyjolt_geometry::{AABox, Plane, Support};
use rustyjolt_math::{Float3, Mat44, Quat, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::Random;
use std::io::{ErrorKind, Result};

const TETRAHEDRON: [Vec3; 4] = [Vec3::zero(), Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z()];

/// Offsets in the saved bytes of [`TETRAHEDRON`]: 4 points, 4 faces, 12 vertices of faces and 12 faces of points.
const CENTER_OF_MASS: usize = 1 + 8 + 4;
const BOUNDS: usize = CENTER_OF_MASS + 12 + 64;
const POINTS: usize = BOUNDS + 24;
const FACES: usize = POINTS + 4 + 4 * 32;
const PLANES: usize = FACES + 4 + 4 * 4;
const VERTEX_IDX: usize = PLANES + 4 + 4 * 16;
const FACE_IDX: usize = VERTEX_IDX + 4 + 12;
const CONVEX_RADIUS: usize = FACE_IDX + 4 + 12 * 2;

fn create(points: &[Vec3], convex_radius: f32) -> ShapeResult {
    ConvexHullShapeSettings::new(points.into(), convex_radius, None).create()
}

fn save(shape: &Shape) -> Vec<u8> {
    let mut data = Vec::new();
    shape.save_binary_state(&mut data).unwrap();
    data
}

fn restore(mut data: &[u8]) -> Result<Shape> {
    Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut data))
}

fn data() -> Vec<u8> {
    let data = save(&create(&TETRAHEDRON, 0.05).unwrap());
    assert_eq!(data.len(), CONVEX_RADIUS + 12);
    data
}

/// Calls all functions of a shape. The results have no meaning.
fn query(shape: &Shape) {
    let id = SubShapeIDCreator::default();
    let direction = Vec3::new(0.5, -1.0, 0.25);
    let transform = Mat44::rotation_translation(Quat::rotation(Vec3::axis_y(), 1.0), direction);
    shape.get_mass_properties();
    shape.get_surface_normal(SubShapeID::default(), direction);
    for scale in [Vec3::one(), Vec3::new(-1.0, 2.0, 0.5)] {
        shape.get_world_space_bounds(transform, scale);
        shape.get_supporting_face(SubShapeID::default(), direction, scale, transform, &mut Face::default());
        shape.get_submerged_volume(transform, scale, &Plane::from_point_and_normal(direction, Vec3::axis_y()));
        for mode in [ESupportMode::ExcludeConvexRadius, ESupportMode::IncludeConvexRadius] {
            let mut buffer = SupportBuffer::default();
            shape.get_support_function(mode, &mut buffer, scale).unwrap().get_support(direction);
        }
        let mut vertices =
            [CollideSoftBodyVertex { inv_mass: 1.0, largest_penetration: -f32::MAX, ..Default::default() }];
        shape.collide_soft_body_vertices(transform, scale, &mut vertices, 0);

        let mut context = shape.get_triangles_start(&AABox::biggest(), direction, Quat::identity(), scale);
        let mut num_triangles = 0;
        loop {
            let count = context.get_triangles_next(32, &mut [Float3::default(); 96], None);
            if count == 0 {
                break;
            }
            num_triangles += count;
        }
        assert_eq!(num_triangles, shape.get_stats().num_triangles as usize);
    }
    let ray = RayCast { origin: -direction, direction: 2.0 * direction };
    shape.cast_ray(&ray, id, &mut RayCastResult::default());
    shape.collide_point(direction, id, &mut AllHitCollisionCollector::default(), ShapeFilterArg::default());
}

#[test]
fn a_file_that_ends_too_early_is_an_error() {
    let data = data();
    for length in 0..data.len() {
        assert_eq!(restore(&data[..length]).err().map(|e| e.kind()), Some(ErrorKind::UnexpectedEof), "{length}");
    }
    assert_eq!(save(&restore(&data).unwrap()), data);
}

/// Wrong bytes give an error or a shape that answers all queries.
#[test]
fn wrong_bytes_do_not_panic() {
    // A flat hull has its own ray test
    let flat = save(&create(&TETRAHEDRON[..3], 0.0).unwrap());
    let mut num_shapes = 0;
    let mut test = |data: &[u8]| {
        if let Ok(shape) = restore(data) {
            query(&shape);
            num_shapes += 1;
        }
    };
    for data in [data(), flat] {
        for at in 1..data.len() {
            for value in (0..=255).step_by(5) {
                let mut data = data.clone();
                data[at] = value;
                test(&data);
            }
        }
        let mut random = Random::new(1);
        for _ in 0..10_000 {
            let mut data = data.clone();
            for _ in 0..3 {
                let at = 1 + random.bits() as usize % (data.len() - 1);
                data[at] = random.bits() as u8;
            }
            test(&data);
        }
    }
    assert!(num_shapes > 1000);
}

#[test]
fn restored_values_are_tested() {
    let data = data();
    let error = |at: usize, bytes: &[u8]| {
        let mut data = data.clone();
        data[at..at + bytes.len()].copy_from_slice(bytes);
        restore(&data).err().map(|e| e.to_string())
    };
    let not_finite = || Some("The convex hull is not finite".to_string());
    for v in [f32::NAN, f32::INFINITY] {
        let v = v.to_le_bytes();
        for at in [CENTER_OF_MASS, BOUNDS, BOUNDS + 12, POINTS + 4, PLANES + 4 + 12] {
            assert_eq!(error(at, &v), not_finite(), "{at}");
        }
        (0..3).for_each(|i| assert_eq!(error(CONVEX_RADIUS + 4 * i, &v), not_finite()));
    }
    assert_eq!(error(POINTS + 4, &f32::MAX.to_le_bytes()), not_finite());
    for v in [f32::NAN, 2.0] {
        assert_eq!(error(PLANES + 4, &v.to_le_bytes()), Some("The convex hull has an invalid plane".into()));
    }
    assert_eq!(error(CONVEX_RADIUS, &(-0.1_f32).to_le_bytes()), Some("Invalid convex radius".into()));

    let invalid = || Some("Invalid convex hull".to_string());
    let point = POINTS + 4 + 32; // The second one
    assert_eq!(error(point + 16, &2_u32.to_le_bytes()), invalid()); // The first face
    assert_eq!(error(point + 16, &u32::MAX.to_le_bytes()), invalid());
    assert_eq!(error(point + 20, &0_u32.to_le_bytes()), invalid()); // The number for shrinking
    assert_eq!(error(point + 20, &4_u32.to_le_bytes()), invalid());
    assert_eq!(error(point + 20, &1_u32.to_le_bytes()), None);
    assert_eq!(error(point + 24, &2_u32.to_le_bytes()), invalid()); // The number of faces
    assert_eq!(error(point + 24, &u32::MAX.to_le_bytes()), invalid());
    let face = FACES + 4 + 4;
    assert_eq!(error(face, &2_u16.to_le_bytes()), invalid()); // The first vertex
    assert_eq!(error(face + 2, &2_u16.to_le_bytes()), invalid()); // The number of vertices
    assert_eq!(error(face + 2, &u16::MAX.to_le_bytes()), invalid());
    assert_eq!(error(VERTEX_IDX + 4, &[4]), invalid());
    assert_eq!(error(FACE_IDX + 4, &4_u16.to_le_bytes()), invalid());

    // The last point with fewer faces, as (for shrinking, all)
    let last_point = |for_shrinking: u32, all: usize| {
        let mut data = data.clone();
        let point = POINTS + 4 + 3 * 32;
        data[point + 20..point + 24].copy_from_slice(&for_shrinking.to_le_bytes());
        data[point + 24..point + 28].copy_from_slice(&(all as u32).to_le_bytes());
        data[FACE_IDX..FACE_IDX + 4].copy_from_slice(&(9 + all as u32).to_le_bytes());
        data.drain(CONVEX_RADIUS - 2 * (3 - all)..CONVEX_RADIUS);
        restore(&data).err().map(|e| e.to_string())
    };
    assert_eq!(last_point(2, 2), None);
    assert_eq!(last_point(3, 2), invalid());
    assert_eq!(last_point(1, 1), invalid());

    // Without points and faces
    let empty = [&data[..POINTS], &[0; 5 * 4], &data[CONVEX_RADIUS..]].concat();
    assert_eq!(restore(&empty).err().unwrap().to_string(), "Invalid convex hull");

    // One plane less than faces
    let plane =
        [&data[..PLANES], &3_u32.to_le_bytes(), &data[PLANES + 4..VERTEX_IDX - 16], &data[VERTEX_IDX..]].concat();
    assert_eq!(restore(&plane).err().unwrap().to_string(), "Invalid convex hull");
}

#[test]
fn wrong_settings_are_errors() {
    let error = |points: &[Vec3], convex_radius| create(points, convex_radius).err().map(|e| e.to_string());
    for radius in [-0.1, f32::NAN] {
        assert_eq!(error(&TETRAHEDRON, radius), Some("Invalid convex radius".into()));
    }
    let mut settings = ConvexHullShapeSettings::new(TETRAHEDRON.into(), 0.1, None);
    settings.max_error_convex_radius = -0.1;
    assert_eq!(settings.create().err().unwrap().to_string(), "Invalid convex radius");

    // C++ gives this text, with numbers as `%g`
    let mut settings = ConvexHullShapeSettings::new(
        [
            [0x3a09_f940, 0xba3f_3bbf, 0xb959_8f26],
            [0x3a40_20c4, 0xba8e_a6de, 0xb8b9_5d18],
            [0x3aa5_5d86, 0x390d_961a, 0x3812_5e5b],
            [0x3aa1_dafd, 0x3a42_193e, 0xbaa2_c10f],
            [0xba8d_e386, 0x3a10_2d1b, 0x381d_c656],
        ]
        .map(|p| p.map(f32::from_bits))
        .map(|[x, y, z]| Vec3::new(x, y, z))
        .into(),
        0.05,
        None,
    );
    settings.hull_tolerance = 1.0e-6;
    let text = "Hull building failed, point 1 had an error of 0.000430851 (relative to tolerance: 430.851)";
    assert_eq!(settings.create().err().unwrap().to_string(), text);

    assert_eq!(error(&TETRAHEDRON[..2], 0.0), Some("Need at least 3 points to make a hull".into()));
    for v in [f32::NAN, f32::INFINITY, f32::MAX, 1.0e15] {
        let points: Vec<_> = (0..4).map(|i| if i == 3 { v * TETRAHEDRON[i] } else { TETRAHEDRON[i] }).collect();
        if let Ok(shape) = create(&points, 0.05) {
            query(&shape);
        }
        let points = TETRAHEDRON.map(|p| v * p);
        assert!(create(&points, 0.05).is_err(), "{v}");
    }
}

/// C++ has the same wrong hits, see `flat_rays` of `golden/hull.rs`. The edge from the last to the first point has no test.
#[test]
fn a_ray_beside_a_hull_of_three_points_can_hit() {
    let shape = create(&TETRAHEDRON[..3], 0.0).unwrap();
    let hits = |x, y| {
        let origin = Vec3::new(x, y, 1.0) - shape.get_center_of_mass();
        let ray = RayCast { origin, direction: Vec3::new(0.0, 0.0, -2.0) };
        shape.cast_ray(&ray, SubShapeIDCreator::default(), &mut RayCastResult::default())
    };
    assert!(hits(0.2, 0.2));
    assert!(!hits(-0.5, 0.2) && !hits(0.8, 0.8));
    // Outside of the hull, one of them far away
    assert!(hits(0.2, -0.5) && hits(5.0, -5.0));
}
