// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Hair".

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "HairTest",
        "Hair",
        Port::NoGolden(None, "its hair model is not in the repository, and its use is not decided"),
        "Hair demo.",
    ),
    Entry::new(
        "HairCollisionTest",
        "Hair Collision",
        Port::NoGolden(None, "waits for the decision about HairTest"),
        "Hair collision demo.",
    ),
    Entry::new(
        "HairGravityPreloadTest",
        "Hair Gravity Preload",
        Port::NoGolden(None, "waits for the decision about HairTest"),
        "Hair gravity preloading demo. This prevents the hair from sagging at the start of the simulation.\nNote: Not fully functional!",
    ),
];
