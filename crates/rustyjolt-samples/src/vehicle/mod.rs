// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Vehicle".

mod motorcycle;
mod tank;
mod vehicle_constraint;
mod vehicle_six_dof;
mod vehicle_stress;
mod vehicle_test;

use crate::registry::{Entry, Port};

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new(
        "VehicleConstraintTest",
        "Car (VehicleConstraint)",
        Port::Equal(|| Box::<vehicle_constraint::VehicleConstraintTest>::default()),
        "Shows how a car could be made with a vehicle constraint.\nUse the arrow keys to drive. Z for hand brake.",
    ),
    Entry::new(
        "MotorcycleTest",
        "Motorcycle (VehicleConstraint)",
        Port::Equal(|| Box::<motorcycle::MotorcycleTest>::default()),
        "This test shows how a motorcycle could be made with the vehicle constraint.\nUse the arrow keys to drive. Z for hand brake.",
    ),
    Entry::new(
        "TankTest",
        "Tank (VehicleConstraint)",
        Port::Equal(|| Box::<tank::TankTest>::default()),
        "Shows how a tank could be made with a vehicle constraint.\nUse the arrow keys to drive. Shift to brake. Enter to fire.",
    ),
    Entry::new(
        "VehicleSixDOFTest",
        "Car (SixDOFConstraint)",
        Port::Equal(|| Box::<vehicle_six_dof::VehicleSixDOFTest>::default()),
        "Shows how a car could be made with a SixDOFConstraint.\nUse the arrow keys to drive.",
    ),
    Entry::new(
        "VehicleStressTest",
        "Vehicle Stress Test",
        Port::Equal(|| Box::<vehicle_stress::VehicleStressTest>::default()),
        "This test simulates a large number of vehicles to test performance.",
    ),
];
