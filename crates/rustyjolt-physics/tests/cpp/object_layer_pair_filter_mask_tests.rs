// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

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
