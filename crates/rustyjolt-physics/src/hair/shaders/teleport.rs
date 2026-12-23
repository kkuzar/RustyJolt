// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::shaders::HairTeleport;
use crate::hair::structs::{HairPosition, HairVelocity};
use rustyjolt_compute::cpu::Threads;
use rustyjolt_compute::hlsl::quat_decompress;

pub(super) fn teleport(s: &mut HairTeleport, threads: Threads) {
    for vtx in threads.x() {
        if vtx >= s.context.num_vertices {
            continue;
        }

        // Initialize position based on the initial vertex data, and velocity to zero
        let position = s.initial_positions.get(vtx);
        let rotation = quat_decompress(s.initial_bishops.get(vtx));
        s.positions.set(vtx, HairPosition { position, rotation });
        s.velocities.set(vtx, HairVelocity::default());
    }
}
