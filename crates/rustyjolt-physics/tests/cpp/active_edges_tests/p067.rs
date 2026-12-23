// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::p065::{test_discrete_cube_slide, test_linear_cast_cube_slide};
use rustyjolt_math::{Mat44, Vec3};
use rustyjolt_physics::*;

/// How much to offset the probe from y = 0 in order to avoid hitting a back instead of a front face.
const PROBE_OFFSET: f32 = 0.1;
const CAPSULE_RADIUS: f32 = 0.1;

/// The capsule is long enough so that with active edges we get a horizontal penetration axis rather than a vertical one.
fn create_probe_capsule() -> Shape {
    CapsuleShapeSettings::new(1.0, CAPSULE_RADIUS, None).create().unwrap()
}

/// A flat height field with the properties of the mesh shape of the other tests.
fn create_height_field_shape() -> Shape {
    let (offset, scale) = (Vec3::new(-3.5, 0.0, -3.5), Vec3::one());
    let settings = HeightFieldShapeSettings::new(vec![0.0; 8 * 8], offset, scale, 8, Vec::new(), Vec::new());
    settings.create().unwrap()
}

/// The position and the penetration axis of a hit that we hope to find.
type ExpectedHit = (Vec3, Vec3);

fn check_match<'a>(
    results: impl ExactSizeIterator<Item = &'a CollideShapeResult> + Clone,
    expected: &[ExpectedHit],
    accuracy_sq: f32,
) {
    assert_eq!(results.len(), expected.len());
    for &(position, axis) in expected {
        let found = results.clone().any(|result| {
            result.contact_point_on2.is_close(position, accuracy_sq)
                && result.penetration_axis.normalized().is_close(axis, accuracy_sq)
        });
        assert!(found, "{position:?} {axis:?}");
    }
}

fn mode(active_edges_only: bool) -> EActiveEdgeMode {
    if active_edges_only { EActiveEdgeMode::CollideOnlyWithActive } else { EActiveEdgeMode::CollideWithAll }
}

/// Collides a probe capsule with the shape in several places to check the active edges.
fn test_collide_shape(shape: &Shape, scale: Vec3, active_edges_only: bool) {
    let mut settings = CollideShapeSettings::default();
    settings.base.active_edge_mode = mode(active_edges_only);
    let capsule = create_probe_capsule();

    let collide = |position: [f32; 2], expected: &[ExpectedHit]| {
        let mut collector = AllHitCollisionCollector::<CollideShapeResult, _>::default();
        CollisionDispatch::collide_shape_vs_shape(
            &capsule,
            shape,
            Vec3::one(),
            scale,
            &Mat44::translation(Vec3::new(position[0], PROBE_OFFSET, position[1])),
            &Mat44::identity(),
            SubShapeIDCreator::default(),
            SubShapeIDCreator::default(),
            &settings,
            &mut collector,
            ShapeFilterArg::default(),
        );
        check_match(collector.hits.iter(), expected, 1.0e-8);
    };

    // Test hitting all active edges
    collide([-3.5, 0.0], &[(Vec3::new(-3.5, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0))]);
    collide([3.5, 0.0], &[(Vec3::new(3.5, 0.0, 0.0), Vec3::new(-1.0, 0.0, 0.0))]);
    collide([0.0, -3.5], &[(Vec3::new(0.0, 0.0, -3.5), Vec3::new(0.0, 0.0, 1.0))]);
    collide([0.0, 3.5], &[(Vec3::new(0.0, 0.0, 3.5), Vec3::new(0.0, 0.0, -1.0))]);

    let axis = |x, y, z| if active_edges_only { Vec3::new(0.0, -1.0, 0.0) } else { Vec3::new(x, y, z) };

    // Test hitting internal edges, this should return two hits
    let at = Vec3::new(-2.5, 0.0, 0.0);
    collide([-2.5, 0.0], &[(at, axis(-1.0, 0.0, 0.0)), (at, axis(1.0, 0.0, 0.0))]);
    let at = Vec3::new(0.0, 0.0, -2.5);
    collide([0.0, -2.5], &[(at, axis(0.0, 0.0, -1.0)), (at, axis(0.0, 0.0, -1.0))]);

    // Test hitting an interior diagonal, this should return two hits
    let at = Vec3::new(-3.0, 0.0, 0.0);
    let diagonal = |sign: f32| {
        let normal = (scale * Vec3::new(sign, 0.0, -sign)).normalized();
        (at, axis(normal.get_x(), normal.get_y(), normal.get_z()))
    };
    collide([-3.0, 0.0], &[diagonal(1.0), diagonal(-1.0)]);
}

/// Casts a probe capsule against the shape in several places to check the active edges.
fn test_cast_shape(shape: &Shape, scale: Vec3, active_edges_only: bool) {
    let mut settings = ShapeCastSettings { return_deepest_point: true, ..Default::default() };
    settings.base.active_edge_mode = mode(active_edges_only);
    let capsule = create_probe_capsule();

    let cast = |position: [f32; 2], direction: [f32; 2], expected: &[ExpectedHit]| {
        let mut collector = AllHitCollisionCollector::<ShapeCastResult, _>::default();
        let start = Mat44::translation(Vec3::new(position[0], PROBE_OFFSET, position[1]));
        let direction = Vec3::new(direction[0], 0.0, direction[1]);
        CollisionDispatch::cast_shape_vs_shape_local_space(
            &ShapeCast::new(&capsule, Vec3::one(), start, direction),
            &settings,
            shape,
            scale,
            ShapeFilterArg::default(),
            &Mat44::identity(),
            SubShapeIDCreator::default(),
            SubShapeIDCreator::default(),
            &mut collector,
        );
        check_match(collector.hits.iter().map(|hit| &hit.base), expected, 1.0e-6);
    };

    // Test hitting all active edges
    cast([-4.0, 0.0], [0.5, 0.0], &[(Vec3::new(-3.5, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0))]);
    cast([4.0, 0.0], [-0.5, 0.0], &[(Vec3::new(3.5, 0.0, 0.0), Vec3::new(-1.0, 0.0, 0.0))]);
    cast([0.0, -4.0], [0.0, 0.5], &[(Vec3::new(0.0, 0.0, -3.5), Vec3::new(0.0, 0.0, 1.0))]);
    cast([0.0, 4.0], [0.0, -0.5], &[(Vec3::new(0.0, 0.0, 3.5), Vec3::new(0.0, 0.0, -1.0))]);

    // Test hitting internal edges, this should return two hits
    let axis = |x, z| if active_edges_only { Vec3::new(0.0, -1.0, 0.0) } else { Vec3::new(x, 0.0, z) };
    let (before, step) = (-2.5 - 1.1 * CAPSULE_RADIUS, 0.2 * CAPSULE_RADIUS);
    let at = Vec3::new(-2.5, 0.0, 0.0);
    cast([before, 0.0], [step, 0.0], &[(at, axis(-1.0, 0.0)), (at, axis(1.0, 0.0))]);
    let at = Vec3::new(0.0, 0.0, -2.5);
    cast([0.0, before], [0.0, step], &[(at, axis(0.0, -1.0)), (at, axis(0.0, -1.0))]);
}

fn for_each_case(test: fn(&Shape, Vec3, bool)) {
    let shape = create_height_field_shape();
    for scale in [Vec3::one(), Vec3::new(-1.0, 1.0, 1.0)] {
        for active_edges_only in [false, true] {
            test(&shape, scale, active_edges_only);
        }
    }
}

// CPP: ActiveEdgesTests::CollideShapeHeightField
#[test]
fn collide_shape_height_field() {
    for_each_case(test_collide_shape);
}

// CPP: ActiveEdgesTests::CastShapeHeightField
#[test]
fn cast_shape_height_field() {
    for_each_case(test_cast_shape);
}

// CPP: ActiveEdgesTests::DiscreteCubeSlideHeightField
#[test]
fn discrete_cube_slide_height_field() {
    test_discrete_cube_slide(create_height_field_shape());
}

// CPP: ActiveEdgesTests::LinearCastCubeSlideHeightField
#[test]
fn linear_cast_cube_slide_height_field() {
    test_linear_cast_cube_slide(create_height_field_shape());
}
