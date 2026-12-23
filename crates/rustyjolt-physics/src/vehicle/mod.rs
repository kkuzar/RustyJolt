// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Vehicles.

mod vehicle_differential;
mod vehicle_engine;
mod vehicle_track;
mod vehicle_transmission;

// Empty until their package is merged. Remove the attribute then
#[allow(unused_imports)]
pub use {vehicle_differential::*, vehicle_engine::*, vehicle_track::*, vehicle_transmission::*};
