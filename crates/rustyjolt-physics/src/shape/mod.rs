// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

mod base;
mod box_shape;
mod capsule_shape;
mod compound_shape;
mod compound_shape_visitors;
mod convex_hull_shape;
mod convex_shape;
mod cylinder_shape;
mod decorated_shape;
#[cfg(feature = "debug-renderer")]
mod draw;
mod empty_shape;
mod get_triangles_context;
mod height_field_shape;
mod mesh_shape;
mod mesh_shape_settings;
mod mutable_compound_shape;
mod offset_center_of_mass_shape;
mod plane_shape;
mod polyhedron_submerged_volume_calculator;
mod rotated_translated_shape;
pub mod scale_helpers;
mod scale_shape;
mod scaled_shape;
mod sphere_shape;
mod static_compound_shape;
mod tapered_capsule_shape;
mod tapered_cylinder_shape;
mod triangle_shape;

pub use base::*;
pub use box_shape::{BoxShape, BoxShapeSettings};
pub use capsule_shape::*;
pub use compound_shape::*;
pub use convex_hull_shape::*;
pub use convex_shape::*;
pub use cylinder_shape::*;
pub use decorated_shape::*;
#[cfg(feature = "debug-renderer")]
pub use draw::ShapeDrawSettings;
pub use empty_shape::*;
pub use get_triangles_context::GetTrianglesContext;
pub use height_field_shape::*;
pub use mesh_shape::*;
pub use mesh_shape_settings::*;
pub use mutable_compound_shape::*;
pub use offset_center_of_mass_shape::*;
pub use plane_shape::*;
pub use polyhedron_submerged_volume_calculator::{
    PolyhedronSubmergedVolumeCalculator, PolyhedronSubmergedVolumeCalculatorPoint,
};
pub use rotated_translated_shape::*;
pub use scaled_shape::*;
pub use sphere_shape::{SphereShape, SphereShapeSettings};
pub use static_compound_shape::*;
pub use tapered_capsule_shape::*;
pub use tapered_cylinder_shape::*;
pub use triangle_shape::*;
