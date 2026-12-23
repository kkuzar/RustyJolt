// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Convex Collision".

mod convex_hull_test;
mod epa;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new("InteractivePairsTest", "Interactive Pairs", Port::Missing, ""),
    Entry::new("EPATest", "EPA Test", Port::Equal(|| Box::<epa::EPATest>::default()), ""),
    Entry::new("ClosestPointTest", "Closest Point", Port::Missing, ""),
    Entry::new("ConvexHullTest", "Convex Hull", Port::Equal(|| Box::<convex_hull_test::ConvexHullTest>::default()), ""),
    Entry::new("ConvexHullShrinkTest", "Convex Hull Shrink", Port::Missing, ""),
    Entry::new("RandomRayTest", "Random Ray", Port::Missing, ""),
    Entry::new("CapsuleVsBoxTest", "Capsule Vs Box", Port::Missing, ""),
];
