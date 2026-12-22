// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_geometry::{IndexedTriangleList, Triangle, indexify};
use rustyjolt_math::VertexList;
use rustyjolt_stream::{enum_attribute, rtti};

/// What a mesh is optimized for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EBuildQuality {
    /// Fast queries.
    #[default]
    FavorRuntimePerformance,
    /// Fast creation.
    FavorBuildSpeed,
}

enum_attribute!(EBuildQuality { FavorRuntimePerformance, FavorBuildSpeed });

/// Creates a shape of triangles. It has no volume, so a dynamic body needs its own mass.
#[derive(Clone)]
pub struct MeshShapeSettings {
    /// The base class of C++.
    pub base: ShapeSettingsBase,
    /// The vertices.
    pub triangle_vertices: VertexList,
    /// The triangles. They are counter clockwise when seen from the front.
    pub indexed_triangles: IndexedTriangleList,
    /// The materials for `material_index` of the triangles. Without materials all indices must be 0.
    pub materials: Vec<Option<PhysicsMaterialRef>>,
    /// The largest number of triangles in a leaf of the tree, from 1 to 8. Fewer are faster and use more memory.
    pub max_triangles_per_leaf: u32,
    /// The cosine of the angle between two triangles from which their shared edge is active. See [`active_edges`].
    pub active_edge_cos_threshold_angle: f32,
    /// Stores `user_data` of the triangles in the shape.
    pub per_triangle_user_data: bool,
    /// What the shape is optimized for.
    pub build_quality: EBuildQuality,
}

rtti!(MeshShapeSettings, "MeshShapeSettings": dyn ShapeSettings {
    ..base,
    "mTriangleVertices": triangle_vertices,
    "mIndexedTriangles": indexed_triangles,
    "mMaterials": materials,
    "mMaxTrianglesPerLeaf": max_triangles_per_leaf,
    "mActiveEdgeCosThresholdAngle": active_edge_cos_threshold_angle,
    "mPerTriangleUserData": per_triangle_user_data,
    "mBuildQuality": build_quality
});

impl Default for MeshShapeSettings {
    fn default() -> Self {
        Self {
            base: ShapeSettingsBase::default(),
            triangle_vertices: Vec::new(),
            indexed_triangles: Vec::new(),
            materials: Vec::new(),
            max_triangles_per_leaf: 8,
            active_edge_cos_threshold_angle: 0.996195,
            per_triangle_user_data: false,
            build_quality: EBuildQuality::default(),
        }
    }
}

impl MeshShapeSettings {
    /// The settings for these triangles. There are no materials by default in C++.
    pub fn new(triangles: &[Triangle], materials: Vec<Option<PhysicsMaterialRef>>) -> Self {
        let (vertices, triangles) = indexify(triangles, 1.0e-4);
        Self::from_indexed(vertices, triangles, materials)
    }

    /// The settings for these triangles. There are no materials by default in C++.
    pub fn from_indexed(
        triangle_vertices: VertexList,
        indexed_triangles: IndexedTriangleList,
        materials: Vec<Option<PhysicsMaterialRef>>,
    ) -> Self {
        let mut settings = Self { triangle_vertices, indexed_triangles, materials, ..Self::default() };
        settings.sanitize();
        settings
    }

    /// Removes degenerate and double triangles. Not ported yet: it needs the format of the triangle tree.
    pub fn sanitize(&mut self) {}
}
