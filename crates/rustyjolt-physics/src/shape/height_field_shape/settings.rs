// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::{LARGE_FLOAT, Vec3};
use rustyjolt_stream::rtti;

/// Creates terrain: a grid of heights. The surface is at `offset + scale * (x, height_samples[y * sample_count + x], y)`.
#[derive(Clone)]
pub struct HeightFieldShapeSettings {
    /// The base class of C++.
    pub base: ShapeSettingsBase,
    /// The position of the first sample.
    pub offset: Vec3,
    /// The size of a square of the grid, and the factor of the heights.
    pub scale: Vec3,
    /// The number of samples in a row. Divided by the block size it is at least 2; a power of 2 is best.
    pub sample_count: u32,
    /// Lower than all samples, to make room for changes. Without effect when it is not.
    pub min_height_value: f32,
    /// Higher than all samples, to make room for changes. Without effect when it is not.
    pub max_height_value: f32,
    /// The number of materials to reserve memory for.
    pub materials_capacity: u32,
    /// The number of samples in a row of a block, from 2 to 8. Larger blocks use less memory and are slower.
    pub block_size: u32,
    /// The precision of a sample in its block, from 1 to 16.
    pub bits_per_sample: u32,
    /// The heights, `sample_count` rows of `sample_count` samples. [`HeightFieldShape::NO_COLLISION_VALUE`] is a hole.
    pub height_samples: Vec<f32>,
    /// For each square of the grid the index in `materials`, `sample_count - 1` rows. Empty when there are no materials.
    pub material_indices: Vec<u8>,
    /// The materials.
    pub materials: Vec<Option<PhysicsMaterialRef>>,
    /// The cosine of the angle between two triangles from which their shared edge is active. See [`active_edges`].
    pub active_edge_cos_threshold_angle: f32,
}

rtti!(HeightFieldShapeSettings, "HeightFieldShapeSettings": dyn ShapeSettings {
    ..base,
    "mHeightSamples": height_samples,
    "mOffset": offset,
    "mScale": scale,
    "mMinHeightValue": min_height_value,
    "mMaxHeightValue": max_height_value,
    "mMaterialsCapacity": materials_capacity,
    "mSampleCount": sample_count,
    "mBlockSize": block_size,
    "mBitsPerSample": bits_per_sample,
    "mMaterialIndices": material_indices,
    "mMaterials": materials,
    "mActiveEdgeCosThresholdAngle": active_edge_cos_threshold_angle
});

impl Default for HeightFieldShapeSettings {
    fn default() -> Self {
        Self {
            base: ShapeSettingsBase::default(),
            offset: Vec3::zero(),
            scale: Vec3::one(),
            sample_count: 0,
            min_height_value: LARGE_FLOAT,
            max_height_value: -LARGE_FLOAT,
            materials_capacity: 0,
            block_size: 2,
            bits_per_sample: 8,
            height_samples: Vec::new(),
            material_indices: Vec::new(),
            materials: Vec::new(),
            active_edge_cos_threshold_angle: 0.996195,
        }
    }
}

impl HeightFieldShapeSettings {
    /// The settings for `sample_count * sample_count` heights. There are no materials by default in C++.
    pub fn new(
        height_samples: Vec<f32>,
        offset: Vec3,
        scale: Vec3,
        sample_count: u32,
        material_indices: Vec<u8>,
        materials: Vec<Option<PhysicsMaterialRef>>,
    ) -> Self {
        Self { height_samples, offset, scale, sample_count, material_indices, materials, ..Self::default() }
    }
}
