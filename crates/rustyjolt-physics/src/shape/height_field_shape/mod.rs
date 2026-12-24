// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `HeightFieldShape`: terrain.

mod edit;
mod materials;
mod query;
mod samples;
mod settings;
mod triangles;
mod walk;

#[cfg(feature = "debug-renderer")]
mod draw;

use self::materials::{MAX_MATERIALS, Materials};
use self::samples::*;
use super::base::invalid;
use super::decorated_shape::is_finite;
use crate::shape::scale_helpers::is_inside_out;
use crate::*;
use rustyjolt_core::sync::{AtomicU32, Mutex, MutexGuard, Ordering::Relaxed, RwLock};
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::{Result, Write};

pub use settings::HeightFieldShapeSettings;
pub(super) use triangles::HeightFieldTriangles;

/// Terrain: a grid of heights that are stored with few bits. Only static and kinematic bodies can have it.
///
/// [`Self::set_heights`] and [`Self::set_materials`] change a shape that bodies use. As in C++, a reader on another
/// thread during [`Self::set_heights`] can see a mix of old and new heights, ranges and edges. Until the edit ends it
/// can also see a height that is neither the old nor the new one, or a hole that was never there, so a query can miss or
/// report a wrong hit; it cannot panic or hang, because no position in the data depends on the data. To prevent this,
/// lock the bodies, or change a [`Self::clone_shape`] and replace the shape of the body. [`Self::get_heights`],
/// [`Self::clone_shape`] and saving the shape wait for the edit.
pub struct HeightFieldShape {
    /// The base class of C++. Change its values before the shape becomes a [`Shape`].
    pub base: ShapeBase,
    offset: Vec3,
    scale: Vec3,
    sample_count: u32,
    block_size: u32,
    bits_per_sample: u8,
    /// All bits of a sample: no collision.
    sample_mask: u16,
    /// The smallest and the largest quantized height, for the bounding box: `min | max << 16`.
    min_max_sample: AtomicU32,
    data: Data,
    materials: RwLock<Materials>,
    /// Only one thread at a time changes the heights.
    edit: Mutex<()>,
    /// What was drawn: not part of a clone or of the saved data.
    #[cfg(feature = "debug-renderer")]
    draw_cache: crate::shape::draw::DrawCache<bool, std::sync::Arc<[rustyjolt_debug::GeometryRef]>>,
}

/// The bits of a sample ID: X, Y and the triangle.
fn sub_shape_id_bits(sample_count: u32) -> u32 {
    2 * (32 - sample_count.saturating_sub(1).leading_zeros()) + 1
}

/// The tests of the sizes, which new and restored shapes share.
fn check_sizes(sample_count: u64, block_size: u32, bits: u32) -> std::result::Result<(), ShapeError> {
    let error = |text: &'static str| Err(ShapeError(text.into()));
    if !(2..=8).contains(&block_size) {
        return error("HeightFieldShape: Block size must be in the range [2, 8]!");
    }
    if !(1..=HeightFieldShape::MAX_BITS_PER_SAMPLE).contains(&bits) {
        return error("HeightFieldShape: Bits per sample must be in the range [1, 16]!");
    }
    // At least 1 grid
    let num_blocks = sample_count / u64::from(block_size);
    if num_blocks < 2 {
        return error("HeightFieldShape: Sample count too low!");
    }
    // The position of a block has 14 bits per axis
    if num_blocks > 1 << 14 {
        return error("HeightFieldShape: Sample count too high!");
    }
    if sub_shape_id_bits(sample_count as u32) > SubShapeID::MAX_BITS {
        return error("HeightFieldShape: Size exceeds the amount of available sub shape ID bits!");
    }
    // C++ calculates the size of the samples in 32 bits, so a larger field overflows there
    if sample_count * sample_count * u64::from(bits) + 7 > u64::from(u32::MAX) {
        return error("HeightFieldShape: Sample count too high!");
    }
    // The positions are in bits. They do not fit for the largest fields on 32-bit systems
    let len: usize = buffer_sizes(sample_count as usize, block_size as usize, bits).iter().sum();
    if len.checked_mul(8).is_none() {
        return error("HeightFieldShape: Sample count too high!");
    }
    Ok(())
}

impl HeightFieldShape {
    /// The height of a sample without collision, to make holes.
    pub const NO_COLLISION_VALUE: f32 = f32::MAX;
    /// The largest value of [`HeightFieldShapeSettings::bits_per_sample`].
    pub const MAX_BITS_PER_SAMPLE: u32 = 16;

    /// The value before it is restored. Not public and not `Default`, because such a shape collides with nothing.
    pub(super) fn empty() -> Self {
        Self {
            base: ShapeBase::default(),
            offset: Vec3::zero(),
            scale: Vec3::one(),
            sample_count: 0,
            block_size: 2,
            bits_per_sample: 8,
            sample_mask: 0xff,
            min_max_sample: AtomicU32::new(u32::MAX),
            data: Data::default(),
            materials: RwLock::new(Materials::default()),
            edit: Mutex::new(()),
            #[cfg(feature = "debug-renderer")]
            draw_cache: Default::default(),
        }
    }

    /// The shape of the settings, with their user data.
    pub fn from_settings(settings: &HeightFieldShapeSettings) -> std::result::Result<Self, ShapeError> {
        let block_size = settings.block_size;
        // The sample count is rounded up to whole blocks. The block size is tested below
        let block = u64::from(block_size).max(1);
        let sample_count = u64::from(settings.sample_count).div_ceil(block) * block;
        check_sizes(sample_count, block_size, settings.bits_per_sample)?;

        let error = |text: String| Err(ShapeError(text.into()));
        let materials = settings.materials.len();
        if materials > MAX_MATERIALS {
            return error("Supporting max 256 materials per height field".into());
        }
        if materials == 0 {
            if !settings.material_indices.is_empty() {
                return error("No materials present, mMaterialIndices should be empty".into());
            }
        } else if let Some(&s) = settings.material_indices.iter().find(|&&s| usize::from(s) >= materials) {
            return error(format!("Material {s} is beyond material list (size: {materials})"));
        }
        // C++ reads outside of the arrays when their sizes are wrong
        let input_count = settings.sample_count as usize;
        if settings.height_samples.len() != input_count * input_count {
            return error("HeightFieldShape: Wrong number of height samples".into());
        }
        if materials > 1 && settings.material_indices.len() != (input_count - 1) * (input_count - 1) {
            return error("HeightFieldShape: Wrong number of material indices".into());
        }
        if !is_finite(settings.offset) || !is_finite(settings.scale) {
            return error("HeightFieldShape: Offset and scale must be finite".into());
        }
        let bounds = [settings.min_height_value, settings.max_height_value];
        if settings.height_samples.iter().chain(&bounds).any(|h| !h.is_finite()) {
            return error("HeightFieldShape: A height is not finite".into());
        }

        let mut shape = Self {
            base: ShapeBase::new(settings.base.user_data),
            offset: settings.offset,
            scale: settings.scale,
            sample_count: sample_count as u32,
            block_size,
            bits_per_sample: settings.bits_per_sample as u8,
            sample_mask: ((1_u32 << settings.bits_per_sample) - 1) as u16,
            ..Self::empty()
        };
        let (min_value, max_value, scale) = settings.determine_min_and_max_sample();
        // Without collision there are no buffers and no materials
        if min_value <= max_value {
            shape.quantize(settings, min_value, scale)?;
            let squares = shape.sample_count as usize - 1;
            shape.materials = RwLock::new(Materials::new(settings, squares, input_count - 1)?);
        }
        Ok(shape)
    }

    /// The part of the constructor of C++ that fills the buffer. `scale` quantizes a height to 16 bits.
    fn quantize(
        &mut self,
        settings: &HeightFieldShapeSettings,
        min_value: f32,
        scale: f32,
    ) -> std::result::Result<(), ShapeError> {
        let (count, block) = (self.sample_count as usize, self.block_size as usize);
        let input_count = settings.sample_count as usize;
        // The samples in 16 bits, the rounded part of the field has no collision
        let mut quantized = vec![NO_COLLISION_VALUE16; count * count];
        for y in 0..input_count {
            for x in 0..input_count {
                let h = settings.height_samples[x + y * input_count];
                if h != Self::NO_COLLISION_VALUE {
                    // Rounded down, and below the maximum so that 1 can be added for the upper bound
                    let height = (scale * (h - min_value)).floor() as i32;
                    quantized[x + y * count] = height.clamp(0, i32::from(MAX_HEIGHT_VALUE16 - 1)) as u16;
                }
            }
        }

        // `get_position` adds 0.5 to a sample to reduce the average error. The smallest value must still be exact, a
        // flat field needs that
        let min_value = min_value - 0.5 / (scale * f32::from(self.sample_mask));
        self.offset =
            Vec3::new(self.offset.get_x(), self.offset.get_y() + self.scale.get_y() * min_value, self.offset.get_z());
        self.scale = Vec3::new(self.scale.get_x(), self.scale.get_y() / scale, self.scale.get_z());
        if !is_finite(self.offset) || !is_finite(self.scale) {
            return Err(ShapeError("HeightFieldShape: The range of the heights is too large".into()));
        }

        // The finest grid of `[min, max]`, as if the number of blocks were a power of 2
        let num_blocks = count / block;
        let levels = max_level(num_blocks);
        let size = 1_usize << levels;
        let mut grid = Vec::with_capacity(size * size);
        for y in 0..size {
            for x in 0..size {
                let (mut min, mut max) = (0xffff, 0);
                // With one row more for the triangles that connect to the next block
                for sy in (y * block..=(y + 1) * block).take_while(|&s| s < count) {
                    for sx in (x * block..=(x + 1) * block).take_while(|&s| s < count) {
                        let h = quantized[sy * count + sx];
                        if h != NO_COLLISION_VALUE16 {
                            (min, max) = (u16::min(min, h), u16::max(max, h + 1));
                        }
                    }
                }
                grid.push((min, max));
            }
        }
        // The coarser grids, to 1x1
        let mut grids = vec![grid];
        for n in (0..levels).rev().map(|level| 1_usize << level) {
            let from = &grids[grids.len() - 1];
            let grid = (0..n * n).map(|i| {
                let (x, y) = (2 * (i % n), 2 * (i / n));
                [(x, y), (x + 1, y), (x, y + 1), (x + 1, y + 1)].iter().fold((0xffff, 0), |(min, max), &(x, y)| {
                    let (other_min, other_max) = from[y * n * 2 + x];
                    (u16::min(min, other_min), u16::max(max, other_max))
                })
            });
            grids.push(grid.collect());
        }
        grids.reverse();
        let (min, max) = grids[0][0];
        self.min_max_sample = AtomicU32::new(u32::from(min) | u32::from(max) << 16);

        self.data = Data::new(buffer_sizes(count, block, self.bits_per_sample.into()), &[]);
        let max_stride = num_blocks.div_ceil(2);
        let mut index = 0;
        for level in 0..levels {
            let in_n = 1_usize << level;
            // The finest grid is not stored as a power of 2
            let out_n = in_n.min(max_stride);
            for y in 0..out_n {
                for x in 0..out_n {
                    for entry in 0..4 {
                        let from = (y * 2 + entry / 2) * 2 * in_n + x * 2 + entry % 2;
                        let (min, max) = grids[level as usize + 1][from];
                        self.data.set_range(index, entry, min, max);
                    }
                    index += 1;
                }
            }
        }

        let finest = &grids[grids.len() - 1];
        for y in 0..count {
            for x in 0..count {
                let h = if x < input_count && y < input_count {
                    settings.height_samples[x + y * input_count]
                } else {
                    Self::NO_COLLISION_VALUE
                };
                let sample = if h == Self::NO_COLLISION_VALUE {
                    self.sample_mask
                } else {
                    let (min, max) = finest[y / block * size + x / block];
                    // `sample_mask` segments in the range of the block; `get_position` takes their middle
                    let h_min = min_value + f32::from(min) / scale;
                    let h_delta = f32::from(max - min) / scale;
                    let height = ((h - h_min) * f32::from(self.sample_mask) / h_delta).floor() as i32;
                    height.clamp(0, i32::from(self.sample_mask) - 1) as u16
                };
                self.data.set(self.sample_bit(x, y), self.sample_mask.into(), sample.into());
            }
        }

        // All edges are active until they are calculated, also those of the rounded part of the field
        let edges_end = 8 * self.data.len();
        for bit in (self.data.edges..edges_end).step_by(8) {
            self.data.set(bit, 0xff, 0xff);
        }
        self.calculate_active_edges(
            [0, 0, input_count - 1, input_count - 1],
            |x, y| settings.height_samples[y * input_count + x],
            settings.scale.get_y(),
            settings.active_edge_cos_threshold_angle,
        );
        Ok(())
    }

    fn sample_bit(&self, x: usize, y: usize) -> usize {
        self.data.samples + (y * self.sample_count as usize + x) * usize::from(self.bits_per_sample)
    }

    /// The quantized height of a sample. C++ calls it `GetHeightSample`.
    #[inline(always)]
    fn sample(&self, x: usize, y: usize) -> u16 {
        self.data.get(self.sample_bit(x, y)) as u16 & self.sample_mask
    }

    /// The offset and scale to decode the samples of a block to 16 bits. C++ calls it `GetBlockOffsetAndScale`.
    #[inline(always)]
    fn block_offset_and_scale(&self, block_x: usize, block_y: usize, max_level: u32) -> (f32, f32) {
        let num_blocks = (self.sample_count / self.block_size) as usize;
        let offset = grid_offset(max_level - 1);
        let block = offset + (block_y >> 1) * num_blocks.div_ceil(2) + (block_x >> 1);
        let (min, max) = self.data.range(block, ((block_y & 1) << 1) + (block_x & 1));
        let (min, max) = (i32::from(min), i32::from(max));
        (min as f32, (max - min) as f32 / f32::from(self.sample_mask))
    }

    /// The number of samples in a row, rounded up to a multiple of the block size.
    pub fn get_sample_count(&self) -> u32 {
        self.sample_count
    }

    /// The number of samples in a row of a block.
    pub fn get_block_size(&self) -> u32 {
        self.block_size
    }

    /// The lowest height that [`Self::set_heights`] can store.
    pub fn get_min_height_value(&self) -> f32 {
        self.offset.get_y()
    }

    /// The highest height that [`Self::set_heights`] can store.
    pub fn get_max_height_value(&self) -> f32 {
        self.offset.get_y() + self.scale.get_y() * f32::from(MAX_HEIGHT_VALUE16)
    }

    /// The position of a sample, `x` and `y` below [`Self::get_sample_count`]. A hole has a position too.
    pub fn get_position(&self, x: u32, y: u32) -> Vec3 {
        debug_assert!(x < self.sample_count && y < self.sample_count);
        if self.data.is_empty() {
            return self.offset + self.scale * Vec3::new(x as f32, 0.0, y as f32);
        }
        let (x, y) = (x.min(self.sample_count - 1) as usize, y.min(self.sample_count - 1) as usize);
        let block = self.block_size as usize;
        let level = max_level(self.sample_count as usize / block);
        let (offset, scale) = self.block_offset_and_scale(x / block, y / block, level);
        // 0.5 is added to the quantized value to reduce the error, see `quantize`
        let height = offset + (0.5 + f32::from(self.sample(x, y))) * scale;
        self.offset + self.scale * Vec3::new(x as f32, height, y as f32)
    }

    /// Tests if a sample is a hole.
    pub fn is_no_collision(&self, x: u32, y: u32) -> bool {
        debug_assert!(x < self.sample_count && y < self.sample_count);
        let last = self.sample_count.saturating_sub(1);
        self.data.is_empty() || self.sample(x.min(last) as usize, y.min(last) as usize) == self.sample_mask
    }

    /// The point of the surface above or below `position` (in the space of the shape, along Y) and its triangle. `None`
    /// for a hole and outside of the field.
    pub fn project_onto_surface(&self, position: Vec3) -> Option<(Vec3, SubShapeID)> {
        if self.data.is_empty() {
            return None;
        }
        let integer_space = (position - self.offset) / self.scale;
        let end = (self.sample_count - 1) as f32;
        let (x_frac, y_frac) = (integer_space.get_x(), integer_space.get_z());
        // C++ lets NaN pass, which is undefined there
        if !(x_frac >= 0.0 && x_frac < end && y_frac >= 0.0 && y_frac < end) {
            return None;
        }
        let (x, y) = (x_frac.floor() as u32, y_frac.floor() as u32);
        let (x_frac, y_frac) = (x_frac - x as f32, y_frac - y as f32);

        // Both triangles share the diagonal
        if self.is_no_collision(x, y) || self.is_no_collision(x + 1, y + 1) {
            return None;
        }
        let triangle = u32::from(y_frac < x_frac);
        let third = if triangle == 0 { (x, y + 1) } else { (x + 1, y) };
        if self.is_no_collision(third.0, third.1) {
            return None;
        }
        let v1 = self.get_position(x, y);
        let v3 = self.get_position(x + 1, y + 1);
        let surface_position = if triangle == 0 {
            let v2 = self.get_position(x, y + 1);
            v1 + y_frac * (v2 - v1) + x_frac * (v3 - v2)
        } else {
            let v3_other = self.get_position(x + 1, y);
            v1 + y_frac * (v3 - v3_other) + x_frac * (v3_other - v1)
        };
        let id = (x + y * self.sample_count) * 2 + triangle;
        let id = SubShapeIDCreator::default().push_id(id, sub_shape_id_bits(self.sample_count)).get_id();
        Some((surface_position, id))
    }

    /// The square and the triangle in it (0 is the lower one) of a sub shape ID.
    pub fn get_sub_shape_coordinates(&self, id: SubShapeID) -> (u32, u32, u32) {
        let (id, remainder) = id.pop_id(sub_shape_id_bits(self.sample_count));
        debug_assert!(remainder.is_empty(), "Invalid subshape ID");
        // An ID that is not of this shape must not read outside of the field
        let (last, count) = (self.sample_count.saturating_sub(2), self.sample_count.max(1));
        (((id >> 1) % count).min(last), ((id >> 1) / count).min(last), id & 1)
    }

    /// The corners of the triangle of a sub shape ID, counter clockwise seen from above.
    fn get_triangle(&self, id: SubShapeID) -> [Vec3; 3] {
        let (x, y, triangle) = self.get_sub_shape_coordinates(id);
        let v1 = self.get_position(x, y);
        let v2 = self.get_position(x + 1, y + 1);
        if triangle == 0 { [v1, self.get_position(x, y + 1), v2] } else { [v1, v2, self.get_position(x + 1, y)] }
    }

    /// A copy that can be changed while queries use this shape. It waits for a running [`Self::set_heights`], so that
    /// it has the heights of before or after the edit. C++ calls it `Clone`.
    pub fn clone_shape(&self) -> Self {
        let (bytes, min_max_sample) = self.heights_between_edits();
        let sizes = self.buffer_sizes();
        Self {
            base: ShapeBase::new(self.base.get_user_data()),
            offset: self.offset,
            scale: self.scale,
            sample_count: self.sample_count,
            block_size: self.block_size,
            bits_per_sample: self.bits_per_sample,
            sample_mask: self.sample_mask,
            min_max_sample: AtomicU32::new(min_max_sample),
            data: if self.data.is_empty() { Data::default() } else { Data::new(sizes, &bytes) },
            materials: RwLock::new(self.materials().clone()),
            edit: Mutex::new(()),
            // As in C++ the clone has the batches
            #[cfg(feature = "debug-renderer")]
            draw_cache: self.draw_cache.copied(),
        }
    }

    /// Keeps the heights unchanged until it is dropped. Take it to keep what is read.
    fn lock_edits(&self) -> MutexGuard<'_, ()> {
        self.edit.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// The buffer and the range of the samples, not in the middle of an edit.
    fn heights_between_edits(&self) -> (Vec<u8>, u32) {
        let _editor = self.lock_edits();
        (self.data.bytes(), self.min_max_sample.load(Relaxed))
    }

    fn buffer_sizes(&self) -> [usize; 3] {
        buffer_sizes(self.sample_count as usize, self.block_size as usize, self.bits_per_sample.into())
    }
}

impl CustomShape for HeightFieldShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::HeightField
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::HeightField
    }

    fn base(&self) -> &ShapeBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ShapeBase {
        &mut self.base
    }

    fn must_be_static(&self) -> bool {
        true
    }

    fn get_local_bounds(&self) -> AABox {
        let value = self.min_max_sample.load(Relaxed);
        let (min, max) = (value as u16, (value >> 16) as u16);
        let last = self.sample_count.wrapping_sub(1) as f32;
        if min == NO_COLLISION_VALUE16 {
            // Without collision: the center point
            let center = self.offset + 0.5 * self.scale * Vec3::new(last, 0.0, last);
            return AABox::new(center, center);
        }
        AABox::new(
            self.offset + self.scale * Vec3::new(0.0, f32::from(min), 0.0),
            self.offset + self.scale * Vec3::new(last, f32::from(max), last),
        )
    }

    fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        sub_shape_id_bits(self.sample_count)
    }

    fn get_inner_radius(&self) -> f32 {
        0.0
    }

    fn get_volume(&self) -> f32 {
        0.0
    }

    fn get_mass_properties(&self) -> MassProperties {
        MassProperties::default()
    }

    fn get_stats(&self) -> Stats {
        let materials = self.materials();
        let squares = self.sample_count.saturating_sub(1);
        Stats {
            size_bytes: size_of::<Self>()
                + materials.list.len() * size_of::<Option<PhysicsMaterialRef>>()
                + self.data.len()
                + materials.indices.len(),
            num_triangles: if self.data.is_empty() { 0 } else { squares * squares * 2 },
        }
    }

    fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        let (x, y, _) = self.get_sub_shape_coordinates(id);
        self.get_material_at(x, y)
    }

    fn get_surface_normal(&self, id: SubShapeID, _local_surface_position: Vec3) -> Vec3 {
        let [v1, v2, v3] = self.get_triangle(id);
        // The corner that is not on the diagonal is `v2` below it and `v3` above it
        if self.get_sub_shape_coordinates(id).2 == 0 {
            (v3 - v2).cross(v1 - v2).normalized()
        } else {
            (v1 - v3).cross(v2 - v3).normalized()
        }
    }

    fn get_supporting_face(
        &self,
        id: SubShapeID,
        _direction: Vec3,
        scale: Vec3,
        center_of_mass_transform: Mat44,
        vertices: &mut Face,
    ) {
        let mut triangle = self.get_triangle(id);
        if is_inside_out(scale) {
            triangle.swap(1, 2);
        }
        let transform = center_of_mass_transform.pre_scaled(scale);
        triangle.into_iter().for_each(|v| vertices.push(transform * v));
    }

    fn get_submerged_volume(&self, _: Mat44, _: Vec3, _: &Plane) -> SubmergedVolume {
        debug_assert!(false, "Not supported");
        SubmergedVolume::default()
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        self.cast_ray_closest(ray, id, hit)
    }

    fn cast_ray_all(
        &self,
        this: &Shape,
        ray: &RayCast,
        settings: &RayCastSettings,
        id: SubShapeIDCreator,
        collector: &mut CastRayCollector,
        filter: ShapeFilterArg,
    ) {
        if filter.should_collide(this, id.get_id()) {
            self.cast_ray_collect(ray, settings, id, collector);
        }
    }

    /// A height field has no volume, so no point is inside it.
    fn collide_point(
        &self,
        _: &Shape,
        _: Vec3,
        _: SubShapeIDCreator,
        _: &mut CollidePointCollector,
        _: ShapeFilterArg,
    ) {
    }

    fn collide_soft_body_vertices(
        &self,
        center_of_mass_transform: Mat44,
        scale: Vec3,
        vertices: &mut [CollideSoftBodyVertex],
        colliding_shape_index: i32,
    ) {
        self.collide_vertices(center_of_mass_transform, scale, vertices, colliding_shape_index);
    }

    fn get_triangles_start<'a>(
        &'a self,
        bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'a> {
        HeightFieldTriangles::start(self, bounds, position_com, rotation, scale)
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(EShapeSubType::HeightField, stream)?;
        self.offset.save_binary_state(stream)?;
        self.scale.save_binary_state(stream)?;
        self.sample_count.save_binary_state(stream)?;
        self.block_size.save_binary_state(stream)?;
        self.bits_per_sample.save_binary_state(stream)?;
        // Before the writes, which must not happen under the lock
        let (bytes, min_max) = self.heights_between_edits();
        (min_max as u16).save_binary_state(stream)?;
        ((min_max >> 16) as u16).save_binary_state(stream)?;
        let (indices, bits) = {
            let materials = self.materials();
            (materials.indices.clone(), materials.bits)
        };
        indices.save_binary_state(stream)?;
        bits.save_binary_state(stream)?;
        (!self.data.is_empty()).save_binary_state(stream)?;
        u8::save_elements(&bytes, stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        self.offset.restore_binary_state(stream)?;
        self.scale.restore_binary_state(stream)?;
        self.sample_count.restore_binary_state(stream)?;
        self.block_size.restore_binary_state(stream)?;
        self.bits_per_sample.restore_binary_state(stream)?;
        let (mut min, mut max) = (0_u16, 0_u16);
        min.restore_binary_state(stream)?;
        max.restore_binary_state(stream)?;
        self.min_max_sample = AtomicU32::new(u32::from(min) | u32::from(max) << 16);
        let mut materials = Materials::default();
        materials.indices.restore_binary_state(stream)?;
        materials.bits.restore_binary_state(stream)?;
        let mut has_heights = false;
        has_heights.restore_binary_state(stream)?;

        check_sizes(self.sample_count.into(), self.block_size, self.bits_per_sample.into()).map_err(invalid)?;
        let count = self.sample_count as usize;
        if !count.is_multiple_of(self.block_size as usize) || !is_finite(self.offset) || !is_finite(self.scale) {
            return Err(invalid("Invalid height field"));
        }
        let squares = (count - 1) * (count - 1);
        let without_indices = materials.bits == 0 && materials.indices.is_empty();
        // More than 8 bits come from a large `materials_capacity`
        let with_indices = (1..=32).contains(&materials.bits)
            && Materials::indices_len(squares, materials.bits) == Ok(materials.indices.len());
        if !without_indices && !with_indices {
            return Err(invalid("Invalid material indices"));
        }
        self.sample_mask = ((1_u32 << self.bits_per_sample) - 1) as u16;
        self.materials = RwLock::new(materials);
        self.data = Data::default();
        if has_heights {
            let sizes = self.buffer_sizes();
            // The memory grows with the data, so a wrong size costs nothing
            let mut bytes = Vec::new();
            u8::restore_elements(&mut bytes, sizes.iter().sum(), stream)?;
            self.data = Data::new(sizes, &bytes);
        }
        Ok(())
    }

    fn save_material_state(&self) -> Vec<Option<PhysicsMaterialRef>> {
        self.get_material_list()
    }

    fn restore_material_state(&mut self, list: &[Option<PhysicsMaterialRef>]) -> Result<()> {
        if list.len() > MAX_MATERIALS {
            return Err(invalid("Supporting max 256 materials per height field"));
        }
        self.materials.write().unwrap_or_else(|e| e.into_inner()).list = list.to_vec();
        Ok(())
    }
}

/// Run by `cargo kani -p rustyjolt-physics`.
#[cfg(kani)]
mod proofs {
    use super::*;

    /// The sub shape ID of a triangle gives its square again. Larger fields take the solver too long.
    #[kani::proof]
    fn height_field_sub_shape_id() {
        let mut shape = HeightFieldShape::empty();
        shape.sample_count = kani::any();
        kani::assume((4..=256).contains(&shape.sample_count));
        let (x, y, triangle): (u32, u32, u32) = (kani::any(), kani::any(), kani::any());
        kani::assume(x < shape.sample_count - 1 && y < shape.sample_count - 1 && triangle < 2);
        let id = shape.encode_sub_shape_id(SubShapeIDCreator::default(), x, y, triangle);
        assert!(shape.get_sub_shape_coordinates(id) == (x, y, triangle));
        kani::cover!(shape.sample_count == 256 && x == 254 && y == 254 && triangle == 1);
    }

    /// An ID that is not of the shape gives a square in the field.
    #[kani::proof]
    fn height_field_wrong_sub_shape_id() {
        let mut shape = HeightFieldShape::empty();
        shape.sample_count = kani::any();
        kani::assume((4..=1 << 15).contains(&shape.sample_count));
        // Not more bits than those of the shape: debug assertions look at them
        let (value, bits): (u32, u32) = (kani::any(), shape.get_sub_shape_id_bits_recursive());
        kani::assume(value < 1 << bits);
        let id = SubShapeIDCreator::default().push_id(value, bits).get_id();
        let (x, y, triangle) = shape.get_sub_shape_coordinates(id);
        assert!(x < shape.sample_count - 1 && y < shape.sample_count - 1 && triangle < 2);
        kani::cover!(x == shape.sample_count - 2);
    }
}
