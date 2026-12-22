// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::{HASH_SEED, Hash, hash_bytes};
use rustyjolt_math::{Float3, Vec3};
use rustyjolt_stream::rtti;
use std::ops::{Deref, DerefMut};

/// A triangle that has the indices of its vertices.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct IndexedTriangleNoMaterial {
    /// The indices of the vertices.
    pub idx: [u32; 3],
}

/// A triangle with indices and a material. It has all functions of [`IndexedTriangleNoMaterial`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct IndexedTriangle {
    triangle: IndexedTriangleNoMaterial,
    /// The index of the material.
    pub material_index: u32,
    /// Free for use by the application, for example for the original index of the triangle.
    pub user_data: u32,
}

rtti!(IndexedTriangleNoMaterial, "IndexedTriangleNoMaterial" { "mIdx": idx });
rtti!(IndexedTriangle, "IndexedTriangle" { ..triangle, "mMaterialIndex": material_index, "mUserData": user_data });

/// A list of triangles with indices.
pub type IndexedTriangleList = Vec<IndexedTriangle>;

impl IndexedTriangleNoMaterial {
    /// Creates a triangle.
    pub const fn new(i1: u32, i2: u32, i3: u32) -> Self {
        Self { idx: [i1, i2, i3] }
    }

    /// Tests if the triangles have the same vertices in the same order, from any start.
    pub fn is_equivalent(&self, rhs: &Self) -> bool {
        let [a, b, c] = rhs.idx;
        self.idx == [a, b, c] || self.idx == [b, c, a] || self.idx == [c, a, b]
    }

    /// Tests if the triangles have the same vertices in the opposite order.
    pub fn is_opposite(&self, rhs: &Self) -> bool {
        let [a, b, c] = rhs.idx;
        self.idx == [a, c, b] || self.idx == [b, a, c] || self.idx == [c, b, a]
    }

    fn get_vertices(&self, vertices: &[Float3]) -> [Vec3; 3] {
        self.idx.map(|i| vertices[i as usize].into())
    }

    /// Tests if the area is almost zero.
    pub fn is_degenerate(&self, vertices: &[Float3]) -> bool {
        let [v0, v1, v2] = self.get_vertices(vertices);
        (v1 - v0).cross(v2 - v0).is_near_zero(1.0e-12)
    }

    /// Makes the second vertex the first one. The triangle stays the same.
    pub fn rotate(&mut self) {
        self.idx.rotate_left(1);
    }

    /// The center.
    pub fn get_centroid(&self, vertices: &[Float3]) -> Vec3 {
        let [v0, v1, v2] = self.get_vertices(vertices);
        (v0 + v1 + v2) / 3.0
    }
}

impl IndexedTriangle {
    /// Creates a triangle. The material index and the user data are 0 by default in C++.
    pub const fn new(i1: u32, i2: u32, i3: u32, material_index: u32, user_data: u32) -> Self {
        Self { triangle: IndexedTriangleNoMaterial::new(i1, i2, i3), material_index, user_data }
    }

    /// The same triangle, that starts with its lowest index.
    pub fn get_lowest_index_first(&self) -> Self {
        let [a, b, c] = self.idx;
        let mut lowest = *self;
        lowest.idx.rotate_left(if a < b && a < c {
            0
        } else if b <= a && b < c {
            1
        } else {
            2
        });
        lowest
    }
}

impl Deref for IndexedTriangle {
    type Target = IndexedTriangleNoMaterial;

    fn deref(&self) -> &IndexedTriangleNoMaterial {
        &self.triangle
    }
}

impl DerefMut for IndexedTriangle {
    fn deref_mut(&mut self) -> &mut IndexedTriangleNoMaterial {
        &mut self.triangle
    }
}

/// The hash of the bytes of all `words`.
fn hash_words(words: &[u32], seed: u64) -> u64 {
    words.iter().fold(seed, |hash, word| hash_bytes(&word.to_le_bytes(), hash))
}

impl Hash for IndexedTriangleNoMaterial {
    fn get_hash(&self) -> u64 {
        hash_words(&self.idx, HASH_SEED)
    }
}

impl Hash for IndexedTriangle {
    fn get_hash(&self) -> u64 {
        hash_words(&[self.material_index, self.user_data], self.triangle.get_hash())
    }
}
