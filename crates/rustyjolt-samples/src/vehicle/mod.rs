// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Vehicle".

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "VehicleConstraintTest",
        "Car (VehicleConstraint)",
        Port::Missing,
        "Shows how a car could be made with a vehicle constraint.\nUse the arrow keys to drive. Z for hand brake.",
    ),
    Entry::new(
        "MotorcycleTest",
        "Motorcycle (VehicleConstraint)",
        Port::Missing,
        "This test shows how a motorcycle could be made with the vehicle constraint.\nUse the arrow keys to drive. Z for hand brake.",
    ),
    Entry::new(
        "TankTest",
        "Tank (VehicleConstraint)",
        Port::Missing,
        "Shows how a tank could be made with a vehicle constraint.\nUse the arrow keys to drive. Shift to brake. Enter to fire.",
    ),
    Entry::new(
        "VehicleSixDOFTest",
        "Car (SixDOFConstraint)",
        Port::Missing,
        "Shows how a car could be made with a SixDOFConstraint.\nUse the arrow keys to drive.",
    ),
    Entry::new(
        "VehicleStressTest",
        "Vehicle Stress Test",
        Port::Missing,
        "This test simulates a large number of vehicles to test performance.",
    ),
];
