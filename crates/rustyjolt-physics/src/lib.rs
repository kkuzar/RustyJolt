// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Shapes, collision detection, rigid bodies and constraints.

mod island_builder;
mod large_island_splitter;

pub use island_builder::{IslandBuilder, Islands};
pub use large_island_splitter::{Fetch, LargeIslandSplitter, SplitBatch, SplitMasks};
