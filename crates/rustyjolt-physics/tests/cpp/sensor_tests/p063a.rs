// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::contact_listener_tests::logging_contact_listener::EType;
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::shape_filter_tests::SubShapeListener;
use crate::test_layers::layers;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

// CPP: SensorTests::TestSensorVsSubShapes
#[test]
fn sensor_vs_sub_shapes() {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let listener = Arc::new(SubShapeListener::default());
    c.system.set_contact_listener(Some(listener.clone()));

    let (position, rotation) = (RVec3::new(0.0, 10.0, 0.0), Quat::identity());
    let shape = BoxShape::new(Vec3::replicate(5.0), DEFAULT_CONVEX_RADIUS, None).unwrap();
    let mut settings = BodyCreationSettings::new(shape, position, rotation, EMotionType::Static, layers::SENSOR);
    settings.is_sensor = true;
    let sensor = c.create_body(&settings, EActivation::DontActivate);

    // 3 boxes: bottom, middle and top
    let mut settings = StaticCompoundShapeSettings::default();
    for (user_data, y) in [-1.0, 0.0, 1.0].into_iter().enumerate() {
        let mut cube = BoxShapeSettings::new(Vec3::replicate(0.4), DEFAULT_CONVEX_RADIUS, None);
        cube.base_mut().user_data = user_data as u64;
        settings.base.add_shape(Vec3::new(0.0, y, 0.0), rotation, cube, 0);
    }
    let shape = settings.create().unwrap();
    let position = RVec3::new(0.0, 20.0, 0.0);
    let mut settings =
        BodyCreationSettings::new(shape.clone(), position, rotation, EMotionType::Dynamic, layers::MOVING);
    // So that each sub shape has its own calls
    settings.use_manifold_reduction = false;
    let compound = c.create_body(&settings, EActivation::Activate);

    // Until the body passes the origin
    while c.system.get_body_interface().get_position(compound).get_y() > 0.0 {
        c.simulate_single_step();
    }

    let log = listener.take().into_iter().filter(|(kind, _)| [EType::Add, EType::Remove].contains(kind));
    let events: Vec<_> = log
        .map(|(kind, pair)| {
            assert_eq!([pair.body1_id, pair.body2_id], [sensor, compound]);
            assert_eq!(pair.sub_shape_id1, SubShapeID::default());
            (kind, shape.get_sub_shape_user_data(pair.sub_shape_id2))
        })
        .collect();
    let expected = [EType::Add, EType::Remove].into_iter().flat_map(|kind| [0, 1, 2].map(|i| (kind, i)));
    assert_eq!(events, expected.collect::<Vec<_>>());
}
