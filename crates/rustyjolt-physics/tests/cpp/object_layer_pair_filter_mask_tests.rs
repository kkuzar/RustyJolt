// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::contact_listener_tests::logging_contact_listener::{EType, LoggingContactListener, contains};
use rustyjolt_core::{JobSystem, JobSystemSingleThreaded};
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

// CPP: ObjectLayerPairFilterMaskTests::ObjectLayerPairFilterMaskTest
#[test]
fn object_layer_pair_filter_mask_test() {
    const FILTER_DEFAULT: u32 = 1; // The lowest bit
    const FILTER_STATIC: u32 = 2;
    const FILTER_DEBRIS: u32 = 1 << (ObjectLayer::BITS / 2 - 1); // The highest bit
    const FILTER_SENSOR: u32 = 1 << (ObjectLayer::BITS / 2 - 2);
    const FILTER_ALL: u32 = FILTER_DEFAULT | FILTER_STATIC | FILTER_DEBRIS | FILTER_SENSOR;
    const ALL_BITS: u32 = ObjectLayerPairFilterMask::MASK;
    let layer = ObjectLayerPairFilterMask::get_object_layer;

    let pair_filter = ObjectLayerPairFilterMask;

    let mut layer1 = layer(FILTER_DEFAULT, FILTER_ALL);
    let mut layer2 = layer(FILTER_STATIC, FILTER_ALL);
    assert!(pair_filter.should_collide(layer1, layer2));
    assert!(pair_filter.should_collide(layer2, layer1));

    layer1 = layer(FILTER_DEFAULT, FILTER_STATIC);
    layer2 = layer(FILTER_STATIC, FILTER_DEFAULT);
    assert!(pair_filter.should_collide(layer1, layer2));
    assert!(pair_filter.should_collide(layer2, layer1));

    layer1 = layer(FILTER_DEFAULT, FILTER_DEFAULT);
    layer2 = layer(FILTER_STATIC, FILTER_DEFAULT);
    assert!(!pair_filter.should_collide(layer1, layer2));
    assert!(!pair_filter.should_collide(layer2, layer1));

    layer1 = layer(FILTER_DEFAULT, FILTER_STATIC);
    layer2 = layer(FILTER_STATIC, FILTER_STATIC);
    assert!(!pair_filter.should_collide(layer1, layer2));
    assert!(!pair_filter.should_collide(layer2, layer1));

    layer1 = layer(FILTER_DEFAULT | FILTER_DEBRIS, FILTER_ALL);
    layer2 = layer(FILTER_STATIC, FILTER_STATIC);
    assert!(!pair_filter.should_collide(layer1, layer2));
    assert!(!pair_filter.should_collide(layer2, layer1));

    let mut bp_interface = BroadPhaseLayerInterfaceMask::new(4);
    bp_interface.configure_layer(BroadPhaseLayer(0), FILTER_DEFAULT, 0); // Default goes to 0
    bp_interface.configure_layer(BroadPhaseLayer(1), FILTER_STATIC, FILTER_SENSOR); // Static but not sensor goes to 1
    bp_interface.configure_layer(BroadPhaseLayer(2), FILTER_STATIC, 0); // Everything else static goes to 2
    // The last layer is for everything else

    assert_eq!(bp_interface.get_broad_phase_layer(layer(FILTER_DEFAULT, ALL_BITS)), BroadPhaseLayer(0));
    assert_eq!(bp_interface.get_broad_phase_layer(layer(FILTER_ALL, ALL_BITS)), BroadPhaseLayer(0));
    assert_eq!(bp_interface.get_broad_phase_layer(layer(FILTER_STATIC, ALL_BITS)), BroadPhaseLayer(1));
    assert_eq!(bp_interface.get_broad_phase_layer(layer(FILTER_STATIC | FILTER_SENSOR, ALL_BITS)), BroadPhaseLayer(2));
    assert_eq!(bp_interface.get_broad_phase_layer(layer(FILTER_DEBRIS, ALL_BITS)), BroadPhaseLayer(3));

    let bp_filter = ObjectVsBroadPhaseLayerFilterMask(Arc::new(bp_interface));

    assert!(bp_filter.should_collide(layer(FILTER_ALL, FILTER_DEFAULT), BroadPhaseLayer(0)));
    assert!(!bp_filter.should_collide(layer(FILTER_ALL, FILTER_DEFAULT), BroadPhaseLayer(1)));
    assert!(!bp_filter.should_collide(layer(FILTER_ALL, FILTER_DEFAULT), BroadPhaseLayer(2)));
    assert!(bp_filter.should_collide(layer(FILTER_ALL, FILTER_DEFAULT), BroadPhaseLayer(3)));

    assert!(!bp_filter.should_collide(layer(FILTER_ALL, FILTER_STATIC), BroadPhaseLayer(0)));
    assert!(bp_filter.should_collide(layer(FILTER_ALL, FILTER_STATIC), BroadPhaseLayer(1)));
    assert!(bp_filter.should_collide(layer(FILTER_ALL, FILTER_STATIC), BroadPhaseLayer(2)));
    assert!(bp_filter.should_collide(layer(FILTER_ALL, FILTER_STATIC), BroadPhaseLayer(3)));

    assert!(!bp_filter.should_collide(layer(FILTER_ALL, FILTER_SENSOR), BroadPhaseLayer(0)));
    assert!(!bp_filter.should_collide(layer(FILTER_ALL, FILTER_SENSOR), BroadPhaseLayer(1)));
    assert!(!bp_filter.should_collide(layer(FILTER_ALL, FILTER_SENSOR), BroadPhaseLayer(2)));
    assert!(bp_filter.should_collide(layer(FILTER_ALL, FILTER_SENSOR), BroadPhaseLayer(3)));
}

// CPP: ObjectLayerPairFilterMaskTests::ThreeFloorTest
#[test]
fn three_floor_test() {
    use EMotionType::{Dynamic, Static};
    const GROUP_STATIC: u32 = 1;
    const GROUP_FLOOR1: u32 = 2;
    const GROUP_FLOOR2: u32 = 4;
    const GROUP_FLOOR3: u32 = 8;
    const GROUP_ALL: u32 = GROUP_STATIC | GROUP_FLOOR1 | GROUP_FLOOR2 | GROUP_FLOOR3;
    let layer = ObjectLayerPairFilterMask::get_object_layer;

    let mut bp_interface = BroadPhaseLayerInterfaceMask::new(2);
    bp_interface.configure_layer(BroadPhaseLayer(0), GROUP_STATIC, 0); // All that is static
    bp_interface.configure_layer(BroadPhaseLayer(1), GROUP_FLOOR1 | GROUP_FLOOR2 | GROUP_FLOOR3, 0); // The rest
    let bp_interface = Arc::new(bp_interface);
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 1024,
        num_body_mutexes: 0,
        max_body_pairs: 1024,
        max_contact_constraints: 1024,
        broad_phase_layer_interface: bp_interface.clone(),
        object_vs_broad_phase_layer_filter: Arc::new(ObjectVsBroadPhaseLayerFilterMask(bp_interface)),
        object_layer_pair_filter: Arc::new(ObjectLayerPairFilterMask),
    })
    .unwrap();
    let bodies = system.get_body_interface();
    let new_box = |x, y, z| Shape::from(BoxShape::new(Vec3::new(x, y, z), DEFAULT_CONVEX_RADIUS, None).unwrap());
    let create = |shape: &Shape, x: Real, y: Real, motion_type, layer| {
        let position = RVec3::new(x, y, 0.0);
        let settings = BodyCreationSettings::new(shape.clone(), position, Quat::identity(), motion_type, layer);
        let activation = if motion_type == Static { EActivation::DontActivate } else { EActivation::Activate };
        bodies.create_and_add_body(&settings, activation).unwrap()
    };

    // Each floor collides with another group
    let floor_shape = new_box(10.0, 0.1, 10.0);
    let ground = create(&new_box(20.0, 0.1, 20.0), 0.0, 0.0, Static, layer(GROUP_STATIC, GROUP_FLOOR1));
    let floor1 = create(&floor_shape, 0.0, 2.0, Static, layer(GROUP_STATIC, GROUP_FLOOR1));
    let floor2 = create(&floor_shape, 0.0, 4.0, Static, layer(GROUP_STATIC, GROUP_FLOOR2));
    let floor3 = create(&floor_shape, 0.0, 6.0, Static, layer(GROUP_STATIC, GROUP_FLOOR3));

    // Each body collides with another floor
    let box_shape = new_box(0.5, 0.5, 0.5);
    let dynamic_floor1 = create(&box_shape, 0.0, 8.0, Dynamic, layer(GROUP_FLOOR1, GROUP_ALL));
    let dynamic_floor2 = create(&box_shape, 0.0, 9.0, Dynamic, layer(GROUP_FLOOR2, GROUP_ALL));
    let dynamic_floor3 = create(&box_shape, 0.0, 10.0, Dynamic, layer(GROUP_FLOOR3, GROUP_ALL));
    let dynamic_ground = create(&box_shape, 15.0, 8.0, Dynamic, layer(GROUP_FLOOR1, GROUP_ALL));

    let listener = Arc::new(LoggingContactListener::default());
    system.set_contact_listener(Some(listener.clone()));
    let jobs: Arc<dyn JobSystem> = Arc::new(JobSystemSingleThreaded);
    for _ in 0..100 {
        let _ = system.update(1.0 / 60.0, 1, &jobs);
    }

    let log = listener.take();
    let tolerance = 1.1 * system.get_physics_settings().penetration_slop;
    for (body, own_floor, x, y) in [
        (dynamic_floor1, floor1, 0.0, 2.6),
        (dynamic_floor2, floor2, 0.0, 4.6),
        (dynamic_floor3, floor3, 0.0, 6.6),
        (dynamic_ground, ground, 15.0, 0.6),
    ] {
        for floor in [ground, floor1, floor2, floor3] {
            assert_eq!(contains(&log, EType::Add, body, floor), floor == own_floor);
        }
        let distance = (bodies.get_position(body) - RVec3::new(x, y, 0.0)).length();
        assert!(distance <= tolerance as Real);
    }
}
