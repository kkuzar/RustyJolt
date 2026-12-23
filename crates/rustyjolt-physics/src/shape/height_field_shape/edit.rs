// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `GetHeights` and `SetHeights`, and the active edges.

use super::HeightFieldShape;
use super::samples::*;
use crate::active_edges::is_edge_active;
use crate::*;
use rustyjolt_core::sync::Ordering::Relaxed;
use rustyjolt_math::Vec3;

const NO_COLLISION: f32 = HeightFieldShape::NO_COLLISION_VALUE;

pub(super) fn error(text: &'static str) -> ShapeError {
    ShapeError(text.into())
}

/// Returns the index of the first value of the first row, in a slice of length `len` with `rows` rows of `columns`
/// values that start `stride` apart. With a negative stride the first row is the last one in memory.
pub(super) fn first_row(len: usize, columns: usize, rows: usize, stride: isize) -> Result<usize, ShapeError> {
    let before_last_row = stride.unsigned_abs().checked_mul(rows - 1);
    match before_last_row.and_then(|n| n.checked_add(columns)) {
        Some(needed) if needed <= len => Ok(if stride < 0 { needed - columns } else { 0 }),
        _ => Err(error("HeightFieldShape: The slice is too short")),
    }
}

/// The index of the value `x` of row `y`.
pub(super) fn index(first_row: usize, x: usize, y: usize, stride: isize) -> usize {
    first_row.wrapping_add_signed(y as isize * stride) + x
}

impl HeightFieldShape {
    /// Tests that a region starts and ends on a block border in the field.
    fn check_blocks(&self, x: u32, y: u32, size_x: u32, size_y: u32) -> Result<[usize; 4], ShapeError> {
        let count = u64::from(self.sample_count);
        let block = self.block_size;
        let inside = |start: u32, size: u32| {
            u64::from(start) < count && u64::from(start) + u64::from(size) <= count && size.is_multiple_of(block)
        };
        if !x.is_multiple_of(block) || !y.is_multiple_of(block) || !inside(x, size_x) || !inside(y, size_y) {
            return Err(error("HeightFieldShape: The region is not made of blocks of the height field"));
        }
        Ok([x, y, size_x, size_y].map(|v| v as usize))
    }

    /// Calls `set(x, y, height)` for the samples of a region of blocks, block by block. `x` and `y` start at 0.
    fn read_heights(&self, [x, y, size_x, size_y]: [usize; 4], mut set: impl FnMut(usize, usize, f32)) {
        let block = self.block_size as usize;
        let offset_y = self.offset.get_y();
        let level = max_level(self.sample_count as usize / block);
        for block_y in 0..size_y / block {
            for block_x in 0..size_x / block {
                let (mut offset, mut scale) = (offset_y, 0.0);
                if !self.data.is_empty() {
                    let (block_offset, block_scale) =
                        self.block_offset_and_scale(x / block + block_x, y / block + block_y, level);
                    // The math of `get_position`, written out to reduce the calculations per sample
                    scale = block_scale * self.scale.get_y();
                    offset = offset_y + self.scale.get_y() * block_offset + 0.5 * scale;
                }
                for sample_y in 0..block {
                    for sample_x in 0..block {
                        let (out_x, out_y) = (block_x * block + sample_x, block_y * block + sample_y);
                        let height = if self.data.is_empty() {
                            offset
                        } else {
                            let sample = self.sample(x + out_x, y + out_y);
                            if sample != self.sample_mask { offset + f32::from(sample) * scale } else { NO_COLLISION }
                        };
                        set(out_x, out_y, height);
                    }
                }
            }
        }
    }

    /// The heights of a region, row by row, `stride` apart. They differ a little from the heights of the settings;
    /// [`Self::NO_COLLISION_VALUE`] is a hole. The region consists of whole blocks. It waits for a running
    /// [`Self::set_heights`]. C++ calls it `GetHeights`.
    ///
    /// The slice starts at the lowest address: with a negative stride the first row is the last one in memory.
    pub fn get_heights(
        &self,
        x: u32,
        y: u32,
        size_x: u32,
        size_y: u32,
        heights: &mut [f32],
        stride: isize,
    ) -> Result<(), ShapeError> {
        if size_x == 0 || size_y == 0 {
            return Ok(());
        }
        let region = self.check_blocks(x, y, size_x, size_y)?;
        let first = first_row(heights.len(), region[2], region[3], stride)?;
        let _editor = self.lock_edits();
        self.read_heights(region, |x, y, height| heights[index(first, x, y, stride)] = height);
        Ok(())
    }

    /// Changes the heights of a region of whole blocks. `heights` is as in [`Self::get_heights`]. Heights outside of
    /// [`Self::get_min_height_value`] to [`Self::get_max_height_value`] are clamped.
    ///
    /// The blocks before the region are quantized again, so they lose some precision. Other threads can read the shape at
    /// the same time, see [`HeightFieldShape`].
    ///
    /// A height outside of the range of the shape is clamped to it. C++ does that with an `int` that can overflow above
    /// the range, and then gives the bottom on x86 and the top on arm64; here it is always the top.
    pub fn set_heights(
        &self,
        x: u32,
        y: u32,
        size_x: u32,
        size_y: u32,
        heights: &[f32],
        stride: isize,
        active_edge_cos_threshold_angle: f32,
    ) -> Result<(), ShapeError> {
        if size_x == 0 || size_y == 0 {
            return Ok(());
        }
        if self.data.is_empty() {
            return Err(error("HeightFieldShape: A height field without collision cannot be changed"));
        }
        let [x, y, size_x, size_y] = self.check_blocks(x, y, size_x, size_y)?;
        let first = first_row(heights.len(), size_x, size_y, stride)?;
        let new_height = |dx, dy| heights[index(first, dx, dy, stride)];
        if (0..size_y).any(|dy| (0..size_x).any(|dx| new_height(dx, dy).is_nan())) {
            return Err(error("HeightFieldShape: A height is NaN"));
        }
        let _editor = self.lock_edits();

        let (block, count) = (self.block_size as usize, self.sample_count as usize);
        // The blocks before the region change their range, the blocks after it are needed to calculate ranges
        let before = |start: usize| start.saturating_sub(block);
        let (affected_x, affected_y) = (before(x), before(y));
        let (affected_size_x, affected_size_y) = (x + size_x - affected_x, y + size_y - affected_y);
        let width = affected_size_x + if x + size_x < count { block } else { 0 };
        let height = affected_size_y + if y + size_y < count { block } else { 0 };

        // The heights of all these blocks: the old ones around the new ones
        let mut temp = vec![0.0; width * height];
        let (offset_x, offset_y) = (x - affected_x, y - affected_y);
        let (after_x, after_y) = (x + size_x, y + size_y);
        for region in [
            [affected_x, affected_y, width, offset_y],
            [affected_x, y, offset_x, size_y],
            [after_x, y, affected_x + width - after_x, size_y],
            [affected_x, after_y, width, affected_y + height - after_y],
        ] {
            let start = (region[1] - affected_y) * width + region[0] - affected_x;
            self.read_heights(region, |dx, dy, h| temp[start + dy * width + dx] = h);
        }
        for dy in 0..size_y {
            for dx in 0..size_x {
                temp[(offset_y + dy) * width + offset_x + dx] = new_height(dx, dy);
            }
        }

        let num_blocks = count / block;
        let mut level = max_level(num_blocks);
        let (mut range_offset, mut range_stride) = (grid_offset(level - 1), num_blocks.div_ceil(2));
        let (mut start_x, mut start_y) = (affected_x / block, affected_y / block);
        let (mut blocks_x, mut blocks_y) = (affected_size_x / block, affected_size_y / block);
        let range_index = |offset: usize, stride: usize, x: usize, y: usize| {
            (offset + (y >> 1) * stride + (x >> 1), ((y & 1) << 1) + (x & 1))
        };
        let mask = u32::from(self.sample_mask);
        for block_y in 0..blocks_y {
            for block_x in 0..blocks_x {
                let (sample_start_x, sample_start_y) = (block_x * block, block_y * block);

                // The range of the block, with one row more for the triangles to the next block
                let (mut min_value, mut max_value) = (0xffff_i32, 0_i32);
                for sy in sample_start_y..(sample_start_y + block + 1).min(count - affected_y) {
                    for sx in sample_start_x..(sample_start_x + block + 1).min(count - affected_x) {
                        let h = temp[sy * width + sx];
                        if h != NO_COLLISION {
                            let quantized = ((h - self.offset.get_y()) / self.scale.get_y()).floor() as i32;
                            let quantized = quantized.clamp(0, i32::from(MAX_HEIGHT_VALUE16 - 1));
                            min_value = min_value.min(quantized);
                            max_value = max_value.max(quantized + 1);
                        }
                    }
                }
                if min_value > max_value {
                    (min_value, max_value) = (NO_COLLISION_VALUE16.into(), NO_COLLISION_VALUE16.into());
                }
                let (i, entry) = range_index(range_offset, range_stride, start_x + block_x, start_y + block_y);
                self.data.set_range(i, entry, min_value as u16, max_value as u16);

                // The formula of `get_position` solved for the sample, without the 0.5 because we round down
                let offset_block = min_value as f32;
                let scale_block = (max_value - min_value) as f32 / f32::from(self.sample_mask);
                let scale = scale_block * self.scale.get_y();
                let offset = self.offset.get_y() + offset_block * self.scale.get_y();

                for sy in sample_start_y..sample_start_y + block {
                    for sx in sample_start_x..sample_start_x + block {
                        let h = temp[sy * width + sx];
                        let sample = if h != NO_COLLISION {
                            (((h - offset) / scale).floor() as i32).clamp(0, i32::from(self.sample_mask) - 1) as u32
                        } else {
                            mask
                        };
                        self.data.set(self.sample_bit(affected_x + sx, affected_y + sy), mask, sample);
                    }
                }
            }
        }

        // One row more on all sides, for the connected triangles
        let (edges_x, edges_y) = (x.saturating_sub(2), y.saturating_sub(2));
        let edges_size_x = (x + size_x + 1).min(count - 1) - edges_x;
        let edges_size_y = (y + size_y + 1).min(count - 1) - edges_y;
        self.calculate_active_edges(
            [edges_x, edges_y, edges_size_x, edges_size_y],
            |x, y| temp[(y - affected_y) * width + x - affected_x],
            1.0,
            active_edge_cos_threshold_angle,
        );

        // The coarser grids
        while level > 1 {
            // Only the finest grid has half of the blocks as stride
            let (to_offset, to_stride) = (grid_offset(level - 2), 1 << (level - 2));

            // 2x2 blocks at a time, so start at an even position
            (blocks_x, blocks_y) = (blocks_x + (start_x & 1), blocks_y + (start_y & 1));
            (start_x, start_y) = (start_x & !1, start_y & !1);
            for block_y in (start_y..start_y + blocks_y).step_by(2) {
                for block_x in (start_x..start_x + blocks_x).step_by(2) {
                    let from = self.data.range_block(range_index(range_offset, range_stride, block_x, block_y).0);
                    let (min, max) = min_max(from);
                    let (i, entry) = range_index(to_offset, to_stride, block_x >> 1, block_y >> 1);
                    self.data.set_range(i, entry, min, max);
                }
            }

            level -= 1;
            (start_x, start_y) = (start_x >> 1, start_y >> 1);
            (blocks_x, blocks_y) = (blocks_x.div_ceil(2), blocks_y.div_ceil(2));
            (range_offset, range_stride) = (to_offset, to_stride);
        }

        let (min, max) = min_max(self.data.range_block(0));
        self.min_max_sample.store(u32::from(min) | u32::from(max) << 16, Relaxed);
        // Draw the new heights. The batches are dropped after the lock, because that is code of the renderer
        drop(_editor);
        #[cfg(feature = "debug-renderer")]
        self.draw_cache.clear();
        Ok(())
    }

    /// Sets the active edges of the squares in `[x, y, size_x, size_y]` from the heights of the samples. The edges to the
    /// left of the region and below it are not changed. C++ calls it `CalculateActiveEdges`; for the diagram of the
    /// triangles and edges see there.
    pub(super) fn calculate_active_edges(
        &self,
        [x0, y0, size_x, size_y]: [usize; 4],
        height: impl Fn(usize, usize) -> f32,
        heights_scale: f32,
        cos_threshold_angle: f32,
    ) {
        let (scale_x, scale_z) = (self.scale.get_x(), self.scale.get_z());
        let squares = self.sample_count as usize - 1;
        // C++ works in blocks, to limit its temporary memory; the result does not depend on their size
        let mut normals = Vec::new();
        for block_y in (0..size_y).step_by(44) {
            for block_x in (0..size_x).step_by(44) {
                let (x_end, y_end) = (size_x.min(block_x + 44), size_y.min(block_y + 44));
                // One column to the left and one row below the block
                let normals_x = block_x.saturating_sub(1);
                normals.clear();
                for y in block_y..(y_end + 1).min(size_y) {
                    for x in normals_x..x_end {
                        let (x, y) = (x0 + x, y0 + y);
                        let (mut lower, mut upper) = (Vec3::zero(), Vec3::zero());
                        let (x1y1, x2y2) = (height(x, y), height(x + 1, y + 1));
                        if x1y1 != NO_COLLISION && x2y2 != NO_COLLISION {
                            let x1y2 = height(x, y + 1);
                            if x1y2 != NO_COLLISION {
                                let a = Vec3::new(scale_x, heights_scale * (x2y2 - x1y2), 0.0);
                                let b = Vec3::new(0.0, heights_scale * (x1y1 - x1y2), -scale_z);
                                lower = a.cross(b).normalized();
                            }
                            let x2y1 = height(x + 1, y);
                            if x2y1 != NO_COLLISION {
                                let a = Vec3::new(-scale_x, heights_scale * (x1y1 - x2y1), 0.0);
                                let b = Vec3::new(0.0, heights_scale * (x2y2 - x2y1), scale_z);
                                upper = a.cross(b).normalized();
                            }
                        }
                        normals.extend([lower, upper]);
                    }
                }

                let pitch = 2 * (x_end - normals_x);
                for y in block_y..y_end {
                    for x in block_x..x_end {
                        let i = (y - block_y) * pitch + 2 * (x - normals_x);
                        let (global_x, global_y) = (x0 + x, y0 + y);
                        let x1y1 = height(global_x, global_y);
                        let x1y2 = height(global_x, global_y + 1);
                        let x2y2 = height(global_x + 1, global_y + 1);
                        let [x1y1_valid, x1y2_valid, x2y2_valid] = [x1y1, x1y2, x2y2].map(|h| h != NO_COLLISION);
                        let (mut mask, mut flags) = (0b111, 0);
                        if x == 0 {
                            mask &= 0b110; // The normal to the left is not known
                        } else if x1y1_valid && x1y2_valid {
                            let direction = Vec3::new(0.0, heights_scale * (x1y2 - x1y1), scale_z);
                            if is_edge_active(normals[i], normals[i - 1], direction, cos_threshold_angle) {
                                flags |= 0b001;
                            }
                        }
                        if y == size_y - 1 {
                            mask &= 0b101; // The normal below is not known
                        } else if x1y2_valid && x2y2_valid {
                            let direction = Vec3::new(scale_x, heights_scale * (x2y2 - x1y2), 0.0);
                            if is_edge_active(normals[i], normals[i + pitch + 1], direction, cos_threshold_angle) {
                                flags |= 0b010;
                            }
                        }
                        if x1y1_valid && x2y2_valid {
                            let direction = Vec3::new(-scale_x, heights_scale * (x1y1 - x2y2), -scale_z);
                            if is_edge_active(normals[i], normals[i + 1], direction, cos_threshold_angle) {
                                flags |= 0b100;
                            }
                        }
                        self.data.set(self.data.edges + 3 * (global_y * squares + global_x), mask, flags);
                    }
                }
            }
        }
    }
}

/// The smallest and largest value of the 4 ranges of a block, without the ranges that have no collision.
pub(super) fn min_max(range_block: [u16; 8]) -> (u16, u16) {
    (0..4)
        .filter(|&i| range_block[i] != NO_COLLISION_VALUE16)
        .fold((0xffff, 0), |(min, max), i| (min.min(range_block[i]), max.max(range_block[4 + i])))
}
