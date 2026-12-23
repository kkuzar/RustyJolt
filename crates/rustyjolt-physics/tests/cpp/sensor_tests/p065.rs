// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::contact_listener_tests::logging_contact_listener::EType;
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_geometry::IndexedTriangle;
use rustyjolt_math::{Float3, Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

// CPP: SensorTests::TestSimCollideBodyVsBody
#[test]
fn sim_collide_body_vs_body() {
    // A pyramid with a flat top
    let vertices = [
        [1.0, 0.0, 1.0],
        [1.0, 0.0, -1.0],
        [-1.0, 0.0, -1.0],
        [-1.0, 0.0, 1.0],
        [0.1, 1.0, 0.1],
        [0.1, 1.0, -0.1],
        [-0.1, 1.0, -0.1],
        [-0.1, 1.0, 0.1],
    ];
    let indices =
        [[0, 1, 4], [4, 1, 5], [1, 2, 5], [2, 6, 5], [2, 3, 6], [3, 7, 6], [3, 0, 7], [0, 4, 7], [4, 5, 6], [4, 6, 7]];
    let num_triangles = indices.len();
    let pyramid = MeshShapeSettings::from_indexed(
        vertices.map(|[x, y, z]| Float3::new(x, y, z)).to_vec(),
        indices.map(|[a, b, c]| IndexedTriangle::new(a, b, c, 0, 0)).to_vec(),
        Vec::new(),
    )
    .create()
    .unwrap();

    // A floor of many pyramids
    let mut compound = StaticCompoundShapeSettings::default();
    for x in -10..=10 {
        for z in -10..=10 {
            let position = Vec3::new(x as f32 * 2.0, 0.0, z as f32 * 2.0);
            compound.base.add_shape(position, Quat::identity(), pyramid.clone(), 0);
        }
    }
    let compound = compound.create().unwrap();

    // Override the back face mode so that all triangles are hit
    let all: SimCollideBodyVsBody = Arc::new(|body1, body2, transform1, transform2, settings, collector, filter| {
        settings.back_face_mode = EBackFaceMode::CollideWithBackFaces;
        PhysicsSystem::default_sim_collide_body_vs_body(
            body1, body2, transform1, transform2, settings, collector, filter,
        );
    });
    // At most 1 hit for each pair of leaf shapes
    let per_leaf: SimCollideBodyVsBody =
        Arc::new(|body1, body2, transform1, transform2, settings, collector, filter| {
            collide_shape_vs_shape_per_leaf::<AnyHitCollisionCollector<CollideShapeResult, _>>(
                body1.get_shape(),
                body2.get_shape(),
                Vec3::one(),
                Vec3::one(),
                &transform1,
                &transform2,
                SubShapeIDCreator::default(),
                SubShapeIDCreator::default(),
                settings,
                collector,
                filter,
            );
        });
    // At most 1 hit for each pair of bodies
    let per_body: SimCollideBodyVsBody =
        Arc::new(|body1, body2, transform1, transform2, settings, collector, filter| {
            let mut any = AnyHitCollisionCollector::<CollideShapeResult, _>::default();
            CollisionDispatch::collide_shape_vs_shape(
                body1.get_shape(),
                body2.get_shape(),
                Vec3::one(),
                Vec3::one(),
                &transform1,
                &transform2,
                SubShapeIDCreator::default(),
                SubShapeIDCreator::default(),
                settings,
                &mut any,
                filter,
            );
            if let Some(hit) = any.hit {
                collector.add_hit(&hit);
            }
        });

    for (function, expected) in [(all, 11 * 11 * num_triangles), (per_leaf, 11 * 11), (per_body, 1)] {
        let c = PhysicsTestContext::new(1.0 / 60.0, 1);
        let listener = c.listen();

        let floor = c.create_body_with_shape(
            compound.clone(),
            RVec3::zero(),
            Quat::identity(),
            EMotionType::Static,
            EMotionQuality::Discrete,
            layers::NON_MOVING,
            EActivation::DontActivate,
        );

        // A kinematic sensor that also detects static bodies. It is slightly smaller than 11 x 11 pyramids and has all
        // triangles of them.
        let cube = BoxShape::new(Vec3::replicate(10.99), DEFAULT_CONVEX_RADIUS, None).unwrap();
        let position = RVec3::new(0.0, 5.0, 0.0);
        let mut sensor_settings =
            BodyCreationSettings::new(cube, position, Quat::identity(), EMotionType::Kinematic, layers::MOVING);
        sensor_settings.is_sensor = true;
        sensor_settings.collide_kinematic_vs_non_dynamic = true;
        sensor_settings.use_manifold_reduction = false;
        let sensor = c.create_body(&sensor_settings, EActivation::Activate);

        c.system.set_sim_collide_body_vs_body(function);

        // Trigger the calls of the listener
        c.simulate_single_step();

        let log = listener.take();
        let count = log.iter().filter(|e| e.kind == EType::Add && e.body1 == floor && e.body2 == sensor).count();
        assert_eq!(count, expected);
    }
}
