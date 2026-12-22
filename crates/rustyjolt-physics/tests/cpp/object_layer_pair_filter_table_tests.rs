// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::test_layers::{broad_phase_layers, layers};
use rustyjolt_physics::*;

// CPP: ObjectLayerPairFilterTableTests::ObjectLayerPairFilterTableTest
#[test]
fn object_layer_pair_filter_table_test() {
    // Init object layers
    let mut obj_vs_obj_filter = ObjectLayerPairFilterTable::new(layers::NUM_LAYERS);
    obj_vs_obj_filter.enable_collision(layers::MOVING, layers::NON_MOVING);
    obj_vs_obj_filter.enable_collision(layers::MOVING, layers::MOVING);
    obj_vs_obj_filter.enable_collision(layers::MOVING, layers::SENSOR);
    obj_vs_obj_filter.enable_collision(layers::LQ_DEBRIS, layers::NON_MOVING);
    obj_vs_obj_filter.enable_collision(layers::HQ_DEBRIS, layers::NON_MOVING);
    obj_vs_obj_filter.enable_collision(layers::HQ_DEBRIS, layers::MOVING);

    // Check collision pairs
    assert!(!obj_vs_obj_filter.should_collide(layers::NON_MOVING, layers::NON_MOVING));
    assert!(obj_vs_obj_filter.should_collide(layers::NON_MOVING, layers::MOVING));
    assert!(obj_vs_obj_filter.should_collide(layers::NON_MOVING, layers::HQ_DEBRIS));
    assert!(obj_vs_obj_filter.should_collide(layers::NON_MOVING, layers::LQ_DEBRIS));
    assert!(!obj_vs_obj_filter.should_collide(layers::NON_MOVING, layers::SENSOR));

    assert!(obj_vs_obj_filter.should_collide(layers::MOVING, layers::NON_MOVING));
    assert!(obj_vs_obj_filter.should_collide(layers::MOVING, layers::MOVING));
    assert!(obj_vs_obj_filter.should_collide(layers::MOVING, layers::HQ_DEBRIS));
    assert!(!obj_vs_obj_filter.should_collide(layers::MOVING, layers::LQ_DEBRIS));
    assert!(obj_vs_obj_filter.should_collide(layers::MOVING, layers::SENSOR));

    assert!(obj_vs_obj_filter.should_collide(layers::HQ_DEBRIS, layers::NON_MOVING));
    assert!(obj_vs_obj_filter.should_collide(layers::HQ_DEBRIS, layers::MOVING));
    assert!(!obj_vs_obj_filter.should_collide(layers::HQ_DEBRIS, layers::HQ_DEBRIS));
    assert!(!obj_vs_obj_filter.should_collide(layers::HQ_DEBRIS, layers::LQ_DEBRIS));
    assert!(!obj_vs_obj_filter.should_collide(layers::HQ_DEBRIS, layers::SENSOR));

    assert!(obj_vs_obj_filter.should_collide(layers::LQ_DEBRIS, layers::NON_MOVING));
    assert!(!obj_vs_obj_filter.should_collide(layers::LQ_DEBRIS, layers::MOVING));
    assert!(!obj_vs_obj_filter.should_collide(layers::LQ_DEBRIS, layers::HQ_DEBRIS));
    assert!(!obj_vs_obj_filter.should_collide(layers::LQ_DEBRIS, layers::LQ_DEBRIS));
    assert!(!obj_vs_obj_filter.should_collide(layers::LQ_DEBRIS, layers::SENSOR));

    assert!(!obj_vs_obj_filter.should_collide(layers::SENSOR, layers::NON_MOVING));
    assert!(obj_vs_obj_filter.should_collide(layers::SENSOR, layers::MOVING));
    assert!(!obj_vs_obj_filter.should_collide(layers::SENSOR, layers::HQ_DEBRIS));
    assert!(!obj_vs_obj_filter.should_collide(layers::SENSOR, layers::LQ_DEBRIS));
    assert!(!obj_vs_obj_filter.should_collide(layers::SENSOR, layers::SENSOR));

    // Init broad phase layers
    let mut bp_layer_interface = BroadPhaseLayerInterfaceTable::new(layers::NUM_LAYERS, broad_phase_layers::NUM_LAYERS);
    bp_layer_interface.map_object_to_broad_phase_layer(layers::NON_MOVING, broad_phase_layers::NON_MOVING);
    bp_layer_interface.map_object_to_broad_phase_layer(layers::MOVING, broad_phase_layers::MOVING);
    bp_layer_interface.map_object_to_broad_phase_layer(layers::HQ_DEBRIS, broad_phase_layers::MOVING);
    bp_layer_interface.map_object_to_broad_phase_layer(layers::LQ_DEBRIS, broad_phase_layers::LQ_DEBRIS);
    bp_layer_interface.map_object_to_broad_phase_layer(layers::SENSOR, broad_phase_layers::SENSOR);

    // Set layer names
    bp_layer_interface.set_broad_phase_layer_name(broad_phase_layers::NON_MOVING, "NON_MOVING");
    bp_layer_interface.set_broad_phase_layer_name(broad_phase_layers::MOVING, "MOVING");
    bp_layer_interface.set_broad_phase_layer_name(broad_phase_layers::LQ_DEBRIS, "LQ_DEBRIS");
    bp_layer_interface.set_broad_phase_layer_name(broad_phase_layers::SENSOR, "SENSOR");

    // Check layer name interface
    assert_eq!(bp_layer_interface.get_broad_phase_layer_name(broad_phase_layers::NON_MOVING), "NON_MOVING");
    assert_eq!(bp_layer_interface.get_broad_phase_layer_name(broad_phase_layers::MOVING), "MOVING");
    assert_eq!(bp_layer_interface.get_broad_phase_layer_name(broad_phase_layers::LQ_DEBRIS), "LQ_DEBRIS");
    assert_eq!(bp_layer_interface.get_broad_phase_layer_name(broad_phase_layers::SENSOR), "SENSOR");

    // Init object vs broad phase layer filter
    let obj_vs_bp_filter = ObjectVsBroadPhaseLayerFilterTable::new(
        &bp_layer_interface,
        broad_phase_layers::NUM_LAYERS,
        &obj_vs_obj_filter,
        layers::NUM_LAYERS,
    );

    // Check collision pairs
    assert!(!obj_vs_bp_filter.should_collide(layers::NON_MOVING, broad_phase_layers::NON_MOVING));
    assert!(obj_vs_bp_filter.should_collide(layers::NON_MOVING, broad_phase_layers::MOVING));
    assert!(obj_vs_bp_filter.should_collide(layers::NON_MOVING, broad_phase_layers::LQ_DEBRIS));
    assert!(!obj_vs_bp_filter.should_collide(layers::NON_MOVING, broad_phase_layers::SENSOR));

    assert!(obj_vs_bp_filter.should_collide(layers::MOVING, broad_phase_layers::NON_MOVING));
    assert!(obj_vs_bp_filter.should_collide(layers::MOVING, broad_phase_layers::MOVING));
    assert!(!obj_vs_bp_filter.should_collide(layers::MOVING, broad_phase_layers::LQ_DEBRIS));
    assert!(obj_vs_bp_filter.should_collide(layers::MOVING, broad_phase_layers::SENSOR));

    assert!(obj_vs_bp_filter.should_collide(layers::HQ_DEBRIS, broad_phase_layers::NON_MOVING));
    assert!(obj_vs_bp_filter.should_collide(layers::HQ_DEBRIS, broad_phase_layers::MOVING));
    assert!(!obj_vs_bp_filter.should_collide(layers::HQ_DEBRIS, broad_phase_layers::LQ_DEBRIS));
    assert!(!obj_vs_bp_filter.should_collide(layers::HQ_DEBRIS, broad_phase_layers::SENSOR));

    assert!(obj_vs_bp_filter.should_collide(layers::LQ_DEBRIS, broad_phase_layers::NON_MOVING));
    assert!(!obj_vs_bp_filter.should_collide(layers::LQ_DEBRIS, broad_phase_layers::MOVING));
    assert!(!obj_vs_bp_filter.should_collide(layers::LQ_DEBRIS, broad_phase_layers::LQ_DEBRIS));
    assert!(!obj_vs_bp_filter.should_collide(layers::LQ_DEBRIS, broad_phase_layers::SENSOR));

    assert!(!obj_vs_bp_filter.should_collide(layers::SENSOR, broad_phase_layers::NON_MOVING));
    assert!(obj_vs_bp_filter.should_collide(layers::SENSOR, broad_phase_layers::MOVING));
    assert!(!obj_vs_bp_filter.should_collide(layers::SENSOR, broad_phase_layers::LQ_DEBRIS));
    assert!(!obj_vs_bp_filter.should_collide(layers::SENSOR, broad_phase_layers::SENSOR));
}

// CPP: ObjectLayerPairFilterTableTests::ObjectLayerPairFilterTableTest2
#[test]
fn object_layer_pair_filter_table_test2() {
    const N: u8 = 10;
    for (first, second) in [(0_u8, 0_u8), (9, 9), (1, 3), (3, 1), (5, 7), (7, 5)] {
        let mut obj_vs_obj_filter = ObjectLayerPairFilterTable::new(10);
        obj_vs_obj_filter.enable_collision(ObjectLayer(first.into()), ObjectLayer(second.into()));
        for i in 0..N {
            for j in 0..N {
                let should_collide = (i == first && j == second) || (i == second && j == first);
                assert_eq!(
                    obj_vs_obj_filter.should_collide(ObjectLayer(i.into()), ObjectLayer(j.into())),
                    should_collide
                );
            }
        }
    }
}
