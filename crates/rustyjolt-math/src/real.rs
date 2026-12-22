// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#[cfg(not(feature = "double-precision"))]
mod types {
    /// The scalar type of world space positions.
    pub type Real = f32;
    /// Storage for a world space position.
    pub type Real3 = crate::Float3;
    /// A world space position.
    pub type RVec3 = crate::Vec3;
    /// A world space transform.
    pub type RMat44 = crate::Mat44;
}

#[cfg(feature = "double-precision")]
mod types {
    /// The scalar type of world space positions.
    pub type Real = f64;
    /// Storage for a world space position.
    pub type Real3 = crate::Double3;
    /// A world space position.
    pub type RVec3 = crate::DVec3;
    /// A world space transform.
    pub type RMat44 = crate::DMat44;
}

pub use types::*;
