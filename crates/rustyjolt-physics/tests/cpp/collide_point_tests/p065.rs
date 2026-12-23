// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::*;
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_geometry::IndexedTriangle;
use rustyjolt_math::{Quat, RMat44, RVec3};
use rustyjolt_testkit::Random;

// CPP: CollidePointTests::TestCollidePointVsMesh
#[test]
fn collide_point_vs_mesh() {
    // Face indices of a cube
    const INDICES: [[u32; 3]; 12] = [
        [0, 1, 3],
        [0, 3, 2],
        [4, 7, 5],
        [4, 6, 7],
        [2, 3, 6],
        [3, 7, 6],
        [1, 0, 4],
        [1, 4, 5],
        [1, 7, 3],
        [1, 5, 7],
        [0, 2, 6],
        [0, 6, 4],
    ];
    const GRID_SIZE: i32 = 2;
    let grid = || {
        let range = -GRID_SIZE..=GRID_SIZE;
        let (ys, zs) = (range.clone(), range.clone());
        range.flat_map(move |x| {
            let zs = zs.clone();
            ys.clone().flat_map(move |y| zs.clone().map(move |z| Vec3::new(x as f32, y as f32, z as f32)))
        })
    };

    // Create a grid of closed shapes
    let mut random = Random::default();
    let mut settings = MeshShapeSettings::default();
    for center in grid() {
        // Create vertices with randomness
        let first = settings.triangle_vertices.len() as u32;
        for vertex in cube_vertices() {
            let scale = Vec3::new(random.range(0.1, 0.3), random.range(0.1, 0.3), random.range(0.1, 0.3));
            settings.triangle_vertices.push((center + vertex * scale).store_float3());
        }

        // Flip inside out? (inside out shapes should act the same as normal shapes for `collide_point`)
        let flip = center.get_y() as i32 & 1 == 0;

        // Create face indices
        settings.indexed_triangles.extend(INDICES.map(|[a, b, c]| {
            let (b, c) = if flip { (c, b) } else { (b, c) };
            IndexedTriangle::new(first + a, first + b, first + c, 0, 0)
        }));
    }
    let shape = settings.create().unwrap();

    // Create body with random orientation
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let position = RVec3::from(Vec3::random(|| random.bits()));
    let body = c.create_body_with_shape(
        shape.clone(),
        position,
        Quat::random(|| random.bits()),
        EMotionType::Static,
        EMotionQuality::Discrete,
        layers::NON_MOVING,
        EActivation::DontActivate,
    );
    let body_transform = c.system.get_body_interface().get_world_transform(body);
    assert_ne!(body_transform, RMat44::identity());

    // Test points, also with the narrow phase
    let hits = |point: Vec3| {
        let mut collector = AllHitCollisionCollector::default();
        let query = c.system.get_narrow_phase_query();
        query.collide_point(body_transform * point, &mut collector, &(), &(), &(), ShapeFilterArg::default());
        collector.hits.iter().map(|hit| hit.body_id).collect::<Vec<_>>()
    };
    for center in grid() {
        // The center point should hit
        assert_eq!(num_hits(&shape, center), 1);
        assert_eq!(hits(center), [body]);

        // Points outside the hull should not hit
        for probe in cube_probes() {
            let point = center + 0.4 * probe;
            assert_eq!(num_hits(&shape, point), 0);
            assert_eq!(hits(point), []);
        }
    }
}
