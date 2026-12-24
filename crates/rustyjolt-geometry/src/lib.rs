// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Geometric shapes, closest points, collision detection of convex shapes and convex hulls: the `Jolt/Geometry` of C++.
//! `rustyjolt-physics` uses it. You need it only for your own geometry code.
//!
//! Feature `double-precision`: the positions that are [`RVec3`](rustyjolt_math::RVec3) in Jolt have `f64`.

mod aabb_tree;
mod aabox;
mod aabox4;
mod clip_poly;
pub mod closest_point;
mod convex_hull_builder;
mod convex_hull_builder_2d;
mod convex_support;
mod ellipse;
mod epa_convex_hull_builder;
mod epa_penetration_depth;
mod gjk_closest_point;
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

pub use aabb_tree::*;
pub use aabox::AABox;
pub use aabox4::*;
pub use clip_poly::*;
pub use convex_hull_builder::{ConvexHullBuilder, ConvexHullError, Face, MaxError};
pub use convex_hull_builder_2d::{ConvexHullBuilder2D, ConvexHullResult};
pub use convex_support::*;
pub use ellipse::Ellipse;
pub use epa_penetration_depth::{EPAPenetrationDepth, PenetrationStatus};
pub use gjk_closest_point::{CastShapeHit, GJKClosestPoint};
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
