// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the physics draws with a [`DebugRenderer`](rustyjolt_debug::DebugRenderer).

mod bodies;
mod step;
mod submerged;

pub use bodies::{BodyDrawFilter, BodyDrawSettings, EShapeColor};
pub(crate) use step::{DrawnContact, StepDraw};
pub use submerged::draw_submerged_volumes;
pub(crate) use submerged::{submerged, submerged_center, submerged_cut, submerged_of_body};
