// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Geometric shapes, closest points, collision detection of convex shapes and convex hulls.

mod aabox;
pub mod closest_point;
mod indexed_triangle;
mod plane;
mod sphere;
mod triangle;

pub use aabox::AABox;
pub use indexed_triangle::{IndexedTriangle, IndexedTriangleList, IndexedTriangleNoMaterial};
pub use plane::Plane;
pub use sphere::Sphere;
pub use triangle::{Triangle, TriangleList};
