// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Geometric shapes, closest points, collision detection of convex shapes and convex hulls.

pub mod closest_point;
mod convex_hull_builder;
mod convex_hull_builder_2d;

pub use convex_hull_builder::{ConvexHullBuilder, ConvexHullError, Face, MaxError};
pub use convex_hull_builder_2d::{ConvexHullBuilder2D, ConvexHullResult};
