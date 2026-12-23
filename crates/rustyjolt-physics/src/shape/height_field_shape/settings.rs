// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::samples::MAX_HEIGHT_VALUE16;
use crate::*;
use rustyjolt_math::{LARGE_FLOAT, Vec3, std_max, std_min};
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

impl ShapeSettings for HeightFieldShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.cached(|| HeightFieldShape::from_settings(self).map(Shape::from))
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base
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

    /// The smallest and the largest sample, or a value without meaning with the smallest above the largest when all are
    /// holes, and the factor that quantizes `value - smallest` to 16 bits. C++ calls it `DetermineMinAndMaxSample`.
    pub fn determine_min_and_max_sample(&self) -> (f32, f32, f32) {
        let (mut min, mut max) = (self.min_height_value, self.max_height_value);
        for &h in self.height_samples.iter().filter(|&&h| h != HeightFieldShape::NO_COLLISION_VALUE) {
            (min, max) = (std_min(min, h), std_max(max, h));
        }
        // A minimal difference, to not divide by 0
        let difference = std_max(max - min, 1.0e-6);
        (min, max, f32::from(MAX_HEIGHT_VALUE16) / difference)
    }

    /// The number of bits per sample, from 1 to 16, so that no height differs more than `max_error` (without the Y scale)
    /// from its value in the settings. It is 16 for settings that cannot make a shape because of their sizes.
    /// C++ calls it `CalculateBitsPerSampleForError`.
    pub fn calculate_bits_per_sample_for_error(&self, max_error: f32) -> u32 {
        const MAX: u32 = HeightFieldShape::MAX_BITS_PER_SAMPLE;
        let (count, block) = (self.sample_count as usize, self.block_size as usize);
        if block == 0 || self.height_samples.len() as u64 != u64::from(self.sample_count).pow(2) {
            return MAX;
        }
        let mut bits = 1;
        let (min_value, max_value, scale) = self.determine_min_and_max_sample();
        if min_value < max_value {
            for y in (0..count).step_by(block) {
                for x in (0..count).step_by(block) {
                    // The range of the block with a border of 1 sample, as the grids have it
                    let (mut block_min, mut block_max) = (f32::MAX, -f32::MAX);
                    for bx in x..count.min(x.saturating_add(block).saturating_add(1)) {
                        for by in y..count.min(y.saturating_add(block).saturating_add(1)) {
                            let h = self.height_samples[by * count + bx];
                            if h != HeightFieldShape::NO_COLLISION_VALUE {
                                (block_min, block_max) = (std_min(block_min, h), std_max(block_max, h));
                            }
                        }
                    }
                    if block_min >= block_max {
                        continue;
                    }
                    let block_min = min_value + ((block_min - min_value) * scale).floor() / scale;
                    let block_max = min_value + ((block_max - min_value) * scale).ceil() / scale;
                    let block_height = block_max - block_min;
                    for bx in x..count.min(x.saturating_add(block)) {
                        for by in y..count.min(y.saturating_add(block)) {
                            let height = self.height_samples[by * count + bx];
                            if height == HeightFieldShape::NO_COLLISION_VALUE {
                                continue;
                            }
                            loop {
                                let mask = ((1_u32 << bits) - 1) as f32;
                                let quantized = ((height - block_min) * mask / block_height).floor();
                                let quantized = std_min(std_max(quantized, 0.0), mask - 1.0);
                                let dequantized = block_min + (quantized + 0.5) * block_height / mask;
                                if (dequantized - height).abs() <= max_error {
                                    break;
                                }
                                bits += 1;
                                if bits == MAX {
                                    return MAX;
                                }
                            }
                        }
                    }
                }
            }
        }
        bits
    }
}
