// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

mod base;
mod box_shape;
mod convex_shape;
mod get_triangles_context;
mod polyhedron_submerged_volume_calculator;
pub mod scale_helpers;
mod sphere_shape;

pub use base::*;
pub use box_shape::{BoxShape, BoxShapeSettings};
pub use convex_shape::*;
pub use get_triangles_context::GetTrianglesContext;
pub use polyhedron_submerged_volume_calculator::{
    PolyhedronSubmergedVolumeCalculator, PolyhedronSubmergedVolumeCalculatorPoint,
};
pub use sphere_shape::{SphereShape, SphereShapeSettings};
