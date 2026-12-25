// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the simulation of hair on the CPU with C++. See `oracle/src/PhysHairUpdate.cpp`.

use super::hair_scenes::*;
use rustyjolt_compute::cpu::ComputeSystemCPU;
use rustyjolt_physics::hair::{HairShaders, hair_register_shaders};
use rustyjolt_testkit::Golden;

#[test]
fn hair_update() {
    let mut system = ComputeSystemCPU::default();
    hair_register_shaders(&mut system);
    let shaders = HairShaders::new(&system).unwrap();
    let golden = Golden::load("phys.hair_update");
    for (function, features) in [
        ("Falling", 0),
        ("Moving", MOVES),
        ("Skinned", SKIN | MOVES),
        ("PoseOnly", POSE_ONLY | MOVES),
        ("PoseOnlySkinned", POSE_ONLY | MOVES | SKIN | TIMES),
        ("Grid", GRID),
        ("Hulls", HULLS),
        ("Times", TIMES | MOVES | SKIN),
        ("All", TIMES | MOVES | SKIN | GRID | HULLS),
        ("Edges", EDGES | MOVES | SKIN | HULLS),
        ("Large", LARGE | MOVES | SKIN | GRID | HULLS),
        ("Changes", CHANGES | TIMES | MOVES | SKIN | GRID | HULLS),
    ] {
        golden.check(function, |i, o| {
            let (hashes, positions) = update(i.u32(), features, &system, &shaders);
            o.u32s(&hashes);
            if features & LARGE == 0 {
                positions.iter().for_each(|v| o.f32s(&[v.x, v.y, v.z]));
            }
        });
    }
}
