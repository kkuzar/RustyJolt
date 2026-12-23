// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_core::UnorderedSet;
use rustyjolt_geometry::{IndexedTriangleList, Triangle, ValidationContext, indexify};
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

/// Creates a [`MeshShape`].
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

    /// Removes triangles that are degenerate, also after the compression in the shape, and duplicates. The constructors call
    /// it. A triangle with a wrong vertex index stays, so that [`ShapeSettings::create`] can give the error.
    pub fn sanitize(&mut self) {
        let (vertices, triangles) = (&self.triangle_vertices, &mut self.indexed_triangles);
        let context = ValidationContext::new(triangles, vertices);
        let mut unique = UnorderedSet::default();
        unique.reserve(triangles.len());
        for t in (0..triangles.len()).rev() {
            let triangle = triangles[t];
            if triangle.idx.iter().all(|&i| (i as usize) < vertices.len())
                && (triangle.is_degenerate(vertices)
                    || context.is_degenerate(&triangle)
                    || !unique.insert(triangle.get_lowest_index_first()))
            {
                triangles.swap_remove(t);
            }
        }
    }
}

impl ShapeSettings for MeshShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.cached(|| MeshShape::from_settings(self).map(Shape::from))
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base
    }
}
