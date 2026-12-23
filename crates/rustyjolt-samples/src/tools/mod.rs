// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Tools".

mod load_snapshot;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[Entry::new(
    "LoadSnapshotTest",
    "Load Snapshot",
    Port::Equal(|| Box::<load_snapshot::LoadSnapshotTest>::default()),
    "",
)];
