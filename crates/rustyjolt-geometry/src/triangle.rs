// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::{Float3, Vec3};
use rustyjolt_stream::rtti;

/// A triangle with its material.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Triangle {
    /// The vertices.
    pub v: [Float3; 3],
    /// The index of the material.
    pub material_index: u32,
    /// Free for use by the application, for example for the original index of the triangle.
    pub user_data: u32,
}

rtti!(Triangle, "Triangle" { "mV": v, "mMaterialIndex": material_index, "mUserData": user_data });

/// A list of triangles.
pub type TriangleList = Vec<Triangle>;

impl Triangle {
    /// Creates a triangle. The material index and the user data are 0 by default in C++.
    pub const fn new(v1: Vec3, v2: Vec3, v3: Vec3, material_index: u32, user_data: u32) -> Self {
        Self { v: [v1.store_float3(), v2.store_float3(), v3.store_float3()], material_index, user_data }
    }

    /// The center.
    pub fn get_centroid(&self) -> Vec3 {
        let [v1, v2, v3] = self.v.map(Vec3::from);
        (v1 + v2 + v3) * (1.0 / 3.0)
    }
}
