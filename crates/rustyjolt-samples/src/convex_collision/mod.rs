// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Convex Collision".

mod closest_point;
mod epa;
mod interactive_pairs;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "InteractivePairsTest",
        "Interactive Pairs",
        Port::Equal(|| Box::<interactive_pairs::InteractivePairsTest>::default()),
        "",
    ),
    Entry::new("EPATest", "EPA Test", Port::Equal(|| Box::<epa::EPATest>::default()), ""),
    Entry::new(
        "ClosestPointTest",
        "Closest Point",
        Port::Equal(|| Box::<closest_point::ClosestPointTest>::default()),
        "",
    ),
    Entry::new("ConvexHullTest", "Convex Hull", Port::Missing, ""),
    Entry::new("ConvexHullShrinkTest", "Convex Hull Shrink", Port::Missing, ""),
    Entry::new("RandomRayTest", "Random Ray", Port::Missing, ""),
    Entry::new("CapsuleVsBoxTest", "Capsule Vs Box", Port::Missing, ""),
];
