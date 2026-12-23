// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Convex Collision".

mod capsule_vs_box_test;
mod convex_hull_shrink_test;
mod convex_hull_test;
mod epa;
mod random_ray_test;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new("InteractivePairsTest", "Interactive Pairs", Port::Missing, ""),
    Entry::new("EPATest", "EPA Test", Port::Equal(|| Box::<epa::EPATest>::default()), ""),
    Entry::new("ClosestPointTest", "Closest Point", Port::Missing, ""),
    Entry::new("ConvexHullTest", "Convex Hull", Port::Equal(|| Box::<convex_hull_test::ConvexHullTest>::default()), ""),
    Entry::new(
        "ConvexHullShrinkTest",
        "Convex Hull Shrink",
        Port::Equal(|| Box::<convex_hull_shrink_test::ConvexHullShrinkTest>::default()),
        "",
    ),
    Entry::new("RandomRayTest", "Random Ray", Port::Equal(|| Box::<random_ray_test::RandomRayTest>::default()), ""),
    Entry::new(
        "CapsuleVsBoxTest",
        "Capsule Vs Box",
        Port::Equal(|| Box::<capsule_vs_box_test::CapsuleVsBoxTest>::default()),
        "",
    ),
];
