// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Broad Phase".

mod broad_phase_cast_ray;
mod broad_phase_insertion;
mod broad_phase_test;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "BroadPhaseCastRayTest",
        "Cast Ray",
        Port::Equal(|| Box::<broad_phase_cast_ray::BroadPhaseCastRayTest>::default()),
        "Simple test that casts a ray through the broadphase.",
    ),
    Entry::new(
        "BroadPhaseInsertionTest",
        "Insertion",
        Port::Equal(|| Box::<broad_phase_insertion::BroadPhaseInsertionTest>::default()),
        "Test that adds/removes objects to/from the broadphase and casts a ray through the boxes to see if the collision results are correct.",
    ),
];
