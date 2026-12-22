// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Geometric shapes, closest points, collision detection of convex shapes and convex hulls.

mod aabox;
mod aabox4;
mod clip_poly;
pub mod closest_point;
mod convex_hull_builder;
mod convex_hull_builder_2d;
mod ellipse;
mod indexed_triangle;
mod indexify;
mod morton_code;
mod oriented_box;
mod plane;
mod ray_aabox;
mod ray_capsule;
mod ray_cylinder;
mod ray_sphere;
mod ray_triangle;
mod sphere;
mod triangle;

pub use aabox::AABox;
pub use aabox4::*;
pub use clip_poly::*;
pub use convex_hull_builder::{ConvexHullBuilder, ConvexHullError, Face, MaxError};
pub use convex_hull_builder_2d::{ConvexHullBuilder2D, ConvexHullResult};
pub use ellipse::Ellipse;
pub use indexed_triangle::{IndexedTriangle, IndexedTriangleList, IndexedTriangleNoMaterial};
pub use indexify::{deindexify, indexify};
pub use morton_code::MortonCode;
pub use oriented_box::OrientedBox;
pub use plane::Plane;
pub use ray_aabox::*;
pub use ray_capsule::ray_capsule;
pub use ray_cylinder::{ray_cylinder, ray_infinite_cylinder};
pub use ray_sphere::{ray_sphere, ray_sphere_min_max};
pub use ray_triangle::{ray_triangle, ray_triangle4};
pub use sphere::Sphere;
pub use triangle::{Triangle, TriangleList};
