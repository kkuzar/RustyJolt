// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Rig".

mod create_rig;
mod load_rig;
pub(crate) mod ragdoll_loader;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "CreateRigTest",
        "Create Rig",
        Port::Equal(|| Box::<create_rig::CreateRigTest>::default()),
        "Demonstrates how to create a ragdoll from code.",
    ),
    Entry::new(
        "LoadRigTest",
        "Load Rig",
        Port::Equal(|| Box::<load_rig::LoadRigTest>::default()),
        "Loads a ragdoll from disc and simulates it.",
    ),
    Entry::new(
        "LoadSaveRigTest",
        "Load / Save Rig",
        Port::Missing,
        "Loads a ragdoll from disc, writes it to an object stream, loads it again and simulates it.",
    ),
    Entry::new(
        "LoadSaveBinaryRigTest",
        "Load / Save Binary Rig",
        Port::Missing,
        "Loads a ragdoll from disc, writes it to a binary stream, loads it again and simulates it.",
    ),
    Entry::new(
        "KinematicRigTest",
        "Kinematic Rig",
        Port::Missing,
        "Tests a kinematic ragdoll moving towards a wall of boxes.\nAlso demonstrates that kinematic bodies don't get influenced by static bodies.",
    ),
    Entry::new(
        "SoftKeyframedRigTest",
        "Soft Keyframed Rig",
        Port::Missing,
        "Tests a soft keyframed ragdoll moving towards a wall of boxes.\nThis applies velocities to dynamic bodies to force the ragdoll to follow an animation.\nSince the bodies are dynamic, they will collide with static objects.",
    ),
    Entry::new(
        "PoweredRigTest",
        "Powered Rig",
        Port::Missing,
        "Demonstrates how to use motors to drive a ragdoll to a pose.",
    ),
    Entry::new(
        "SkeletonMapperTest",
        "Skeleton Mapper",
        Port::Missing,
        "Shows how you can map a high detail animation skeleton on a low detail physics skeleton and back.",
    ),
    Entry::new("RigPileTest", "Rig Pile", Port::Missing, "Tests the performance of a pile of ragdolls on a terrain."),
    Entry::new(
        "BigWorldTest",
        "Big World",
        Port::Missing,
        "Tests the stability of a pile of ragdolls on a terrain at various distances from the origin.\nRenders far away ragdoll piles at the origin in wireframe.",
    ),
];
