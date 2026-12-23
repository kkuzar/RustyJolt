// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::contact_listener_tests::logging_contact_listener::EType;
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::shape_filter_tests::{SubShapeListener, sub_shape_id};
use crate::test_layers::layers;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// The calls are correct when the body starts and stops to use manifold reduction.
// CPP: PhysicsTests::TestSwitchUseManifoldReduction
#[test]
fn switch_use_manifold_reduction() {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    let listener = Arc::new(SubShapeListener::default());
    c.system.set_contact_listener(Some(listener.clone()));
    let floor = c.create_floor();

    // A compound with 4 boxes
    let cube = Shape::from(BoxShape::new(Vec3::replicate(2.0), DEFAULT_CONVEX_RADIUS, None).unwrap());
    let mut settings = StaticCompoundShapeSettings::default();
    for [x, z] in [[5.0, 0.0], [-5.0, 0.0], [0.0, 5.0], [0.0, -5.0]] {
        settings.base.add_shape(Vec3::new(x, 0.0, z), Quat::identity(), cube.clone(), 0);
    }
    let shape = settings.create().unwrap();
    let ids = [0, 1, 2, 3].map(|index| sub_shape_id(&shape, index));

    // A little in the floor, so that the first step finds the contacts
    let (position, rotation) = (RVec3::new(0.0, 1.99, 0.0), Quat::identity());
    let mut settings = BodyCreationSettings::new(shape, position, rotation, EMotionType::Dynamic, layers::MOVING);
    settings.use_manifold_reduction = true;
    let body = c.create_body(&settings, EActivation::Activate);

    // Each step has 4 calls of `on_contact_validate` and then these
    let step = |expected: &[(EType, usize)]| {
        c.simulate_single_step();
        let log = listener.take();
        assert_eq!(log.len(), 4 + expected.len());
        assert_eq!(log.iter().filter(|(kind, _)| *kind == EType::Validate).count(), 4);
        for &(kind, index) in expected {
            let (sub_shape_id1, sub_shape_id2) = (SubShapeID::default(), ids[index]);
            let pair = SubShapeIDPair { body1_id: floor, sub_shape_id1, body2_id: body, sub_shape_id2 };
            assert!(log.contains(&(kind, pair)), "{kind:?} {index}");
        }
    };

    // With reduction there is 1 contact, because all are in a plane. It is always that of the last box.
    step(&[(EType::Add, 3)]);
    c.system.get_body_interface().set_use_manifold_reduction(body, false);
    step(&[(EType::Persist, 3), (EType::Add, 0), (EType::Add, 1), (EType::Add, 2)]);
    c.system.get_body_interface().set_use_manifold_reduction(body, true);
    step(&[(EType::Persist, 3), (EType::Remove, 0), (EType::Remove, 1), (EType::Remove, 2)]);
}
