// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Convex Collision".

mod capsule_vs_box_test;
mod closest_point;
mod convex_hull_shrink_test;
mod convex_hull_test;
mod epa;
mod interactive_pairs;
mod random_ray_test;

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
