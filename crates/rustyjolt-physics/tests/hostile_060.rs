// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Settings and saved bytes of capsules and cylinders that are wrong.

use rustyjolt_geometry::{AABox, Plane, Support};
use rustyjolt_math::{Float3, Mat44, Quat, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::Random;
use std::io::{ErrorKind, Result};

fn restore(mut data: &[u8]) -> Result<Shape> {
    Shape::restore_from_binary_state(&mut StreamIn::without_factory(&mut data))
}

fn save(shape: &Shape) -> Vec<u8> {
    let mut data = Vec::new();
    shape.save_binary_state(&mut data).unwrap();
    data
}

fn capsule(half_height: f32, radius: f32) -> ShapeResult {
    CapsuleShapeSettings::new(half_height, radius, None).create()
}

fn tapered_capsule(half_height: f32, top_radius: f32, bottom_radius: f32) -> ShapeResult {
    TaperedCapsuleShapeSettings::new(half_height, top_radius, bottom_radius, None).create()
}

fn cylinder(half_height: f32, radius: f32, convex_radius: f32) -> ShapeResult {
    CylinderShapeSettings::new(half_height, radius, convex_radius, None).create()
}

fn tapered_cylinder(half_height: f32, top_radius: f32, bottom_radius: f32, convex_radius: f32) -> ShapeResult {
    TaperedCylinderShapeSettings::new(half_height, top_radius, bottom_radius, convex_radius, None).create()
}

fn shapes() -> [Shape; 4] {
    [capsule(1.0, 0.5), tapered_capsule(1.0, 0.5, 0.7), cylinder(1.0, 0.5, 0.05), tapered_cylinder(1.0, 0.0, 0.7, 0.05)]
        .map(|shape| shape.unwrap())
}

/// All queries end without a panic.
fn query(shape: &Shape) {
    let (transform, id, filter) = (Mat44::identity(), SubShapeIDCreator::default(), ShapeFilterArg::default());
    let (bounds, mass) = (shape.get_local_bounds(), shape.get_mass_properties());
    assert!(bounds.is_valid() && !mass.mass.is_nan());
    assert!(!shape.get_center_of_mass().is_nan() && !mass.inertia.get_diagonal3().is_nan());
    shape.get_volume();
    shape.get_inner_radius();
    for v in [Vec3::zero(), Vec3::one(), Vec3::new(-1.0, 0.0, 0.0), -Vec3::axis_y(), 1.0e20 * Vec3::one()] {
        let scale = shape.make_scale_valid(v);
        assert!(shape.is_valid_scale(scale));
        shape.is_valid_scale(v);
        shape.get_world_space_bounds(transform, scale);
        shape.get_surface_normal(SubShapeID::default(), v);
        shape.get_supporting_face(SubShapeID::default(), v, scale, transform, &mut Face::default());
        shape.get_material(SubShapeID::default());
        for mode in [ESupportMode::ExcludeConvexRadius, ESupportMode::IncludeConvexRadius, ESupportMode::Default] {
            let mut buffer = SupportBuffer::default();
            shape.get_support_function(mode, &mut buffer, scale).unwrap().get_support(v);
        }
        let ray = RayCast { origin: 5.0 * v, direction: -10.0 * v };
        shape.cast_ray(&ray, id, &mut RayCastResult::default());
        let settings = RayCastSettings { treat_convex_as_solid: false, ..Default::default() };
        shape.cast_ray_all(&ray, &settings, id, &mut AllHitCollisionCollector::default(), filter);
        shape.collide_point(v, id, &mut AllHitCollisionCollector::default(), filter);
        let mut vertex = CollideSoftBodyVertex { position: v, inv_mass: 1.0, ..Default::default() };
        vertex.largest_penetration = -f32::MAX;
        shape.collide_soft_body_vertices(transform, scale, &mut [vertex], 0);
        shape.get_submerged_volume(transform, scale, &Plane::new(Vec3::axis_y(), 0.0));
        let mut triangles = shape.get_triangles_start(&AABox::biggest(), v, Quat::identity(), scale);
        while triangles.get_triangles_next(32, &mut [Float3::default(); 96], None) != 0 {}
    }
}

#[test]
fn a_file_that_ends_too_early_is_an_error() {
    for shape in shapes() {
        let data = save(&shape);
        query(&restore(&data).unwrap());
        for length in 0..data.len() {
            assert_eq!(restore(&data[..length]).err().unwrap().kind(), ErrorKind::UnexpectedEof, "{length}");
        }
    }
}

/// Wrong bytes give an error or another shape that works.
#[test]
fn wrong_bytes_do_not_panic() {
    let mut random = Random::new(1);
    let special =
        [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, f32::MAX, 1.0e30, 1.0e18, 1.0e10, 1.0e-20, 1.0e-45, 0.0, -1.0];
    let types = shapes().map(|shape| shape.get_sub_type());
    for shape in shapes() {
        let data = save(&shape);
        let test = |data: &[u8]| {
            if let Ok(shape) = restore(data) {
                assert_eq!(save(&restore(&save(&shape)).unwrap()), save(&shape));
                // Another type of shape has its own tests
                if types.contains(&shape.get_sub_type()) {
                    query(&shape);
                }
            }
        };
        for at in 0..data.len() {
            for value in 0..=255 {
                let mut data = data.clone();
                data[at] = value;
                test(&data);
            }
        }
        let set = |data: &mut [u8], at: usize, value: f32| data[at..at + 4].copy_from_slice(&value.to_le_bytes());
        for at in 0..data.len() - 3 {
            for value in special {
                let mut data = data.clone();
                set(&mut data, at, value);
                test(&data);
            }
        }
        for _ in 0..5_000 {
            // Some of the last numbers, or any bytes
            let mut numbers = data.clone();
            for _ in 0..3 {
                let at = numbers.len() - 4 * (1 + random.bits() as usize % 5);
                set(&mut numbers, at, special[random.bits() as usize % special.len()]);
            }
            test(&numbers);
            let mut bytes = data.clone();
            for _ in 0..4 {
                let at = random.bits() as usize % data.len();
                bytes[at] = random.bits() as u8;
            }
            test(&bytes);
        }
    }
}

fn error(result: ShapeResult) -> String {
    result.unwrap_err().to_string()
}

#[test]
fn wrong_values_are_errors() {
    for bad in [f32::NAN, -1.0] {
        assert_eq!(error(capsule(bad, 1.0)), "Invalid height");
        assert_eq!(error(capsule(1.0, bad)), "Invalid radius");
        assert_eq!(error(tapered_capsule(bad, 1.0, 2.0)), "Invalid height");
        assert_eq!(error(tapered_capsule(1.0, bad, 1.0)), "Invalid top radius");
        assert_eq!(error(tapered_capsule(1.0, 1.0, bad)), "Invalid bottom radius");
        assert_eq!(error(cylinder(bad, 1.0, 0.0)), "Invalid height");
        assert_eq!(error(cylinder(1.0, bad, 0.0)), "Invalid radius");
        assert_eq!(error(cylinder(1.0, 1.0, bad)), "Invalid convex radius");
        assert_eq!(error(tapered_cylinder(bad, 1.0, 2.0, 0.0)), "Invalid height");
        assert_eq!(error(tapered_cylinder(1.0, bad, 1.0, 0.0)), "Invalid top radius");
        assert_eq!(error(tapered_cylinder(1.0, 1.0, bad, 0.0)), "Invalid bottom radius");
        assert_eq!(error(tapered_cylinder(1.0, 1.0, 2.0, bad)), "Invalid convex radius");
    }
    assert_eq!(error(capsule(0.0, 0.0)), "Invalid height");
    assert_eq!(error(tapered_cylinder(0.0, 1.0, 2.0, 0.0)), "Invalid height");
    let settings = TaperedCapsuleShapeSettings::new(1.0, 1.0, 3.0, None);
    let embedded = TaperedCapsuleShape::from_settings(&settings).err().unwrap();
    assert_eq!(embedded.to_string(), "One sphere embedded in other sphere, please use sphere shape instead");
}

/// The calculated values must be numbers, also when the settings are.
#[test]
fn sizes_that_are_too_large_or_too_small_are_errors() {
    const INFINITE: f32 = f32::INFINITY;
    for result in [
        capsule(INFINITE, 1.0),
        capsule(1.0, INFINITE),
        capsule(f32::MAX, f32::MAX),
        tapered_capsule(INFINITE, 1.0, 2.0),
        tapered_capsule(f32::MAX, 1.0, 2.0),
        cylinder(INFINITE, 1.0, 0.0),
        tapered_cylinder(1.0, 1.0, INFINITE, 0.0),
        tapered_cylinder(1.0, 1.0e20, 1.0e21, 0.0),
        // The squares of the radii are 0
        tapered_cylinder(1.0, 0.0, 1.0e-30, 0.0),
    ] {
        assert_eq!(error(result), "Invalid size or density");
    }
    // A planet is not too large
    [capsule(1.0e7, 1.0e7), tapered_capsule(1.0e7, 1.0e7, 2.0e7), cylinder(1.0e7, 1.0e7, 0.0)]
        .into_iter()
        .for_each(|shape| query(&shape.unwrap()));
    query(&tapered_cylinder(1.0e7, 1.0e7, 2.0e7, 0.0).unwrap());
}

/// One sphere is almost in the other: by round off the sine of the side is 1 or more. C++ asserts, but accepts it.
#[test]
fn a_tapered_capsule_with_a_flat_side_is_valid() {
    let test = |half_height, top_radius, bottom_radius| {
        let shape = tapered_capsule(half_height, top_radius, bottom_radius).unwrap();
        query(&shape);
        let restored = restore(&save(&shape)).unwrap();
        assert_eq!(save(&restored), save(&shape));
        assert_eq!(restored.get_sub_type(), EShapeSubType::TaperedCapsule);
    };
    test(0.54138297, 1.6389498, 0.556184);
    let mut random = Random::new(1);
    for _ in 0..2_000 {
        let (top_radius, bottom_radius) = (random.range(0.2, 2.0), random.range(0.2, 2.0));
        let half_height = 0.5 * (top_radius - bottom_radius).abs();
        test(half_height.next_up(), top_radius, bottom_radius);
    }
}
