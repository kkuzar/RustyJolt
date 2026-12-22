// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `Layers.h`.

/// The layers of objects. The first 5 are not used, so that their numbers differ from the broad phase layers.
pub mod layers {
    use rustyjolt_physics::ObjectLayer;

    pub const NON_MOVING: ObjectLayer = ObjectLayer(5);
    pub const MOVING: ObjectLayer = ObjectLayer(6);
    pub const HQ_DEBRIS: ObjectLayer = ObjectLayer(8);
    pub const LQ_DEBRIS: ObjectLayer = ObjectLayer(9);
    pub const SENSOR: ObjectLayer = ObjectLayer(10);
    pub const NUM_LAYERS: u32 = 11;
}

/// The layers of the broad phase.
pub mod broad_phase_layers {
    use rustyjolt_physics::BroadPhaseLayer;

    pub const NON_MOVING: BroadPhaseLayer = BroadPhaseLayer(0);
    pub const MOVING: BroadPhaseLayer = BroadPhaseLayer(1);
    pub const LQ_DEBRIS: BroadPhaseLayer = BroadPhaseLayer(3);
    pub const SENSOR: BroadPhaseLayer = BroadPhaseLayer(5);
    pub const NUM_LAYERS: u32 = 6;
}
