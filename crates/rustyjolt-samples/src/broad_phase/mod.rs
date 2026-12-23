// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Broad Phase".

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "BroadPhaseCastRayTest",
        "Cast Ray",
        Port::Missing,
        "Simple test that casts a ray through the broadphase.",
    ),
    Entry::new(
        "BroadPhaseInsertionTest",
        "Insertion",
        Port::Missing,
        "Test that adds/removes objects to/from the broadphase and casts a ray through the boxes to see if the collision results are correct.",
    ),
];
