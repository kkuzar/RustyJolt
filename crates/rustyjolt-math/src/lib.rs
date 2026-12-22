// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Vector math of RustyJolt. The results are bit-equal to Jolt with `CROSS_PLATFORM_DETERMINISTIC`.
//!
//! Every function follows the SSE4.1 code of Jolt, also on other CPUs. The names are those of Jolt in snake case,
//! without the `s` prefix of static functions: `Vec3::sReplicate` is [`Vec3::replicate`]. C++ functions that
//! load or store with a special alignment have no separate version here.

mod color;
mod dmat44;
mod dvec3;
mod float;
mod mat44;
mod math;
mod ops;
mod quat;
mod real;
mod swizzle;
mod trigonometry;
mod uvec4;
mod vec3;
mod vec4;

pub use color::Color;
pub use dmat44::DMat44;
pub use dvec3::DVec3;
pub use float::{Double3, Float2, Float3, Float4, VertexList};
pub use mat44::Mat44;
pub use math::*;
pub use quat::Quat;
pub use real::{RMat44, RVec3, Real, Real3};
pub use swizzle::*;
pub use trigonometry::*;
pub use uvec4::UVec4;
pub use vec3::Vec3;
pub use vec4::Vec4;
