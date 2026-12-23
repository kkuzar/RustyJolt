// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The layers of all samples. C++: `Samples/Layers.h`.

use rustyjolt_physics::{
    BroadPhaseLayer, BroadPhaseLayerInterface, ObjectLayer, ObjectLayerPairFilter, ObjectVsBroadPhaseLayerFilter,
};

// Layers 0 to 3 are not used, so that they have other values than the broad phase layers
/// Bodies that never move.
pub const NON_MOVING: ObjectLayer = ObjectLayer(4);
/// Bodies that move.
pub const MOVING: ObjectLayer = ObjectLayer(5);
/// Bodies that only collide with `NON_MOVING`.
pub const DEBRIS: ObjectLayer = ObjectLayer(6);
/// Sensors, which only find `MOVING` bodies.
pub const SENSOR: ObjectLayer = ObjectLayer(7);

/// The layers of the broad phase.
#[allow(missing_docs)]
pub mod broad_phase_layers {
    use super::BroadPhaseLayer;

    pub const NON_MOVING: BroadPhaseLayer = BroadPhaseLayer(0);
    pub const MOVING: BroadPhaseLayer = BroadPhaseLayer(1);
    pub const DEBRIS: BroadPhaseLayer = BroadPhaseLayer(2);
    pub const SENSOR: BroadPhaseLayer = BroadPhaseLayer(3);
    pub const UNUSED: BroadPhaseLayer = BroadPhaseLayer(4);
    pub const NUM_LAYERS: u32 = 5;
}

/// The three filters of a system. C++: `BPLayerInterfaceImpl`, `ObjectVsBroadPhaseLayerFilterImpl` and
/// `ObjectLayerPairFilterImpl`.
#[derive(Clone, Copy, Debug)]
pub struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        broad_phase_layers::NUM_LAYERS
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        match layer {
            NON_MOVING => broad_phase_layers::NON_MOVING,
            MOVING => broad_phase_layers::MOVING,
            DEBRIS => broad_phase_layers::DEBRIS,
            SENSOR => broad_phase_layers::SENSOR,
            _ => broad_phase_layers::UNUSED,
        }
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> bool {
        match layer1 {
            NON_MOVING => [broad_phase_layers::MOVING, broad_phase_layers::DEBRIS].contains(&layer2),
            MOVING => [broad_phase_layers::NON_MOVING, broad_phase_layers::MOVING, broad_phase_layers::SENSOR]
                .contains(&layer2),
            DEBRIS => layer2 == broad_phase_layers::NON_MOVING,
            SENSOR => layer2 == broad_phase_layers::MOVING,
            _ => false,
        }
    }
}

impl ObjectLayerPairFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
        match layer1 {
            NON_MOVING => [MOVING, DEBRIS].contains(&layer2),
            MOVING => [NON_MOVING, MOVING, SENSOR].contains(&layer2),
            DEBRIS => layer2 == NON_MOVING,
            SENSOR => layer2 == MOVING,
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The tables of `Layers.h`: a row for each object layer.
    #[test]
    fn layers_collide_as_in_c_plus_plus() {
        // NON_MOVING, MOVING, DEBRIS and SENSOR, the same for the object layers and the broad phase layers
        let table = ["0110", "1101", "1000", "0100"];
        for layer1 in 0..8 {
            let row = |layer2: u8, first: u8| {
                let used = layer1 >= 4 && (first..first + 4).contains(&layer2);
                used && table[usize::from(layer1) - 4].as_bytes()[usize::from(layer2 - first)] == b'1'
            };
            let object = |layer: u8| ObjectLayer(layer.into());
            for layer2 in 0..8 {
                let collides = ObjectLayerPairFilter::should_collide(&Layers, object(layer1), object(layer2));
                assert_eq!(collides, row(layer2, 4), "{layer1} {layer2}");
            }
            for layer2 in 0..5 {
                let broad_phase = BroadPhaseLayer(layer2);
                let collides = ObjectVsBroadPhaseLayerFilter::should_collide(&Layers, object(layer1), broad_phase);
                assert_eq!(collides, row(layer2, 0), "{layer1} {layer2}");
            }
            let expected = if layer1 < 4 { 4 } else { layer1 - 4 };
            assert_eq!(Layers.get_broad_phase_layer(object(layer1)), BroadPhaseLayer(expected));
        }
    }
}
