// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Water".

mod boat;
mod water_shape;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "WaterShapeTest",
        "Shapes",
        Port::Equal(|| Box::<water_shape::WaterShapeTest>::default()),
        "Shows buoyancy of various shapes.",
    ),
    Entry::new(
        "BoatTest",
        "Boat",
        Port::Equal(|| Box::<boat::BoatTest>::default()),
        "Shows how a boat could be constructed and how waves could be simulated.",
    ),
];
