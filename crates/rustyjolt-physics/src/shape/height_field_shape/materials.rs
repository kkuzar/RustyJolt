// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The material of each square: an index of the fewest bits.

use super::HeightFieldShape;
use super::edit::{error, first_row, index};
use crate::*;
use rustyjolt_core::sync::RwLockReadGuard;
use std::sync::Arc;

/// The largest number of materials: the indices are `u8`.
pub(super) const MAX_MATERIALS: usize = 256;

#[derive(Clone, Default)]
pub(super) struct Materials {
    pub(super) list: Vec<Option<PhysicsMaterialRef>>,
    /// `bits` bits per square, and one byte more, so that 2 bytes can be read at each position.
    pub(super) indices: Vec<u8>,
    pub(super) bits: u32,
}

/// A mask of `bits` bits, up to 32.
fn low_bits(bits: u32) -> u32 {
    u32::MAX.checked_shr(32 - bits).unwrap_or(0)
}

/// The number of bits for an index in a list of `count` materials.
fn bits_for(count: usize) -> u32 {
    usize::BITS - (count - 1).leading_zeros()
}

impl Materials {
    /// The number of bytes of `indices` for `squares` squares. An error when a position of a bit does not fit in `usize`,
    /// which happens only on 32-bit systems.
    pub(super) fn indices_len(squares: usize, bits: u32) -> Result<usize, ShapeError> {
        let num_bits = squares.checked_mul(bits as usize);
        Ok(num_bits.ok_or_else(|| error("HeightFieldShape: Too many material indices"))?.div_ceil(8) + 1)
    }

    /// The index of a square. It is 0 when there are no indices.
    fn get(&self, square: usize, bits: u32) -> u16 {
        let bit = square * bits as usize;
        let bytes = self.indices.get(bit >> 3..(bit >> 3) + 2);
        let value = bytes.map_or(0, |b| u32::from(u16::from_le_bytes([b[0], b[1]])));
        ((value >> (bit & 7)) & low_bits(bits)) as u16
    }

    fn set(&mut self, square: usize, index: u16) {
        let bit = square * self.bits as usize;
        let bytes = &mut self.indices[bit >> 3..(bit >> 3) + 2];
        let mut value = u16::from_le_bytes([bytes[0], bytes[1]]);
        // An index has at most 8 bits that are not 0, so the 2 bytes have all of them for any number of bits
        value &= !((low_bits(self.bits) << (bit & 7)) as u16);
        value |= index << (bit & 7);
        bytes.copy_from_slice(&value.to_le_bytes());
    }

    /// The materials of the settings for a field of `squares` squares in a row. The settings have `input_squares`, which
    /// is less when the sample count was rounded. C++ calls it `StoreMaterialIndices`.
    pub(super) fn new(
        settings: &super::HeightFieldShapeSettings,
        squares: usize,
        input_squares: usize,
    ) -> Result<Self, ShapeError> {
        let mut materials = Self { list: settings.materials.clone(), ..Self::default() };
        let capacity = settings.materials_capacity as usize;
        if materials.list.len() > 1 || capacity > 1 {
            materials.bits = bits_for(materials.list.len().max(capacity));
            materials.indices = vec![0; Self::indices_len(squares * squares, materials.bits)?];
            if materials.list.len() > 1 {
                for y in 0..input_squares {
                    for x in 0..input_squares {
                        let index = settings.material_indices[x + y * input_squares];
                        materials.set(x + y * squares, index.into());
                    }
                }
            }
        }
        Ok(materials)
    }

    /// The material of a square. It is the default one when the index is not in the list, which only restored data has.
    fn material(&self, square: usize) -> PhysicsMaterialRef {
        let index = if self.list.len() == 1 { 0 } else { usize::from(self.get(square, self.bits)) };
        self.list.get(index).cloned().flatten().unwrap_or_else(|| default_physics_material().clone())
    }
}

impl HeightFieldShape {
    pub(super) fn materials(&self) -> RwLockReadGuard<'_, Materials> {
        self.materials.read().unwrap_or_else(|e| e.into_inner())
    }

    /// The material of the square at `(x, y)`. C++ calls it `GetMaterial`.
    pub fn get_material_at(&self, x: u32, y: u32) -> PhysicsMaterialRef {
        let squares = self.sample_count as usize - 1;
        debug_assert!((x as usize) < squares && (y as usize) < squares);
        self.materials().material(x as usize + y as usize * squares)
    }

    /// The list that the indices of [`Self::get_materials`] are for.
    pub fn get_material_list(&self) -> Vec<Option<PhysicsMaterialRef>> {
        self.materials().list.clone()
    }

    /// Tests that a region of squares is in the field. There is one square less in a row than samples.
    fn check_squares(&self, x: u32, y: u32, size_x: u32, size_y: u32) -> Result<[usize; 4], ShapeError> {
        let count = u64::from(self.sample_count);
        if u64::from(x) + u64::from(size_x) >= count || u64::from(y) + u64::from(size_y) >= count {
            return Err(error("HeightFieldShape: The region is not in the height field"));
        }
        Ok([x, y, size_x, size_y].map(|v| v as usize))
    }

    /// The material indices of a region of squares, row by row, `stride` apart, see [`Self::get_heights`].
    pub fn get_materials(
        &self,
        x: u32,
        y: u32,
        size_x: u32,
        size_y: u32,
        indices: &mut [u8],
        stride: isize,
    ) -> Result<(), ShapeError> {
        if size_x == 0 || size_y == 0 {
            return Ok(());
        }
        let [x, y, size_x, size_y] = self.check_squares(x, y, size_x, size_y)?;
        let first = first_row(indices.len(), size_x, size_y, stride)?;
        let squares = self.sample_count as usize - 1;
        let materials = self.materials();
        for dy in 0..size_y {
            for dx in 0..size_x {
                indices[index(first, dx, dy, stride)] =
                    materials.get(x + dx + (y + dy) * squares, materials.bits) as u8;
            }
        }
        Ok(())
    }

    /// Sets the materials of a region of squares. `indices` is as in [`Self::get_materials`], but for `list`; without a
    /// list it is for [`Self::get_material_list`]. The materials of `list` that the shape does not have are added.
    ///
    /// Returns `false` when that gives more than 256 materials. Then the squares do not change, but the list of the shape
    /// can have some of the new materials.
    pub fn set_materials(
        &self,
        x: u32,
        y: u32,
        size_x: u32,
        size_y: u32,
        indices: &[u8],
        stride: isize,
        list: Option<&[Option<PhysicsMaterialRef>]>,
    ) -> Result<bool, ShapeError> {
        if size_x == 0 || size_y == 0 {
            return Ok(true);
        }
        let [x, y, size_x, size_y] = self.check_squares(x, y, size_x, size_y)?;
        let first = first_row(indices.len(), size_x, size_y, stride)?;
        let new_index = |dx, dy| usize::from(indices[index(first, dx, dy, stride)]);
        let mut materials = self.materials.write().unwrap_or_else(|e| e.into_inner());

        let count = list.map_or(materials.list.len(), <[_]>::len);
        if (0..size_y).any(|dy| (0..size_x).any(|dx| new_index(dx, dy) >= count)) {
            return Err(error("HeightFieldShape: A material index is beyond the material list"));
        }
        let mut remap: Vec<u8> = (0..count).map(|i| i as u8).collect();
        if let Some(list) = list {
            for (entry, material) in remap.iter_mut().zip(list) {
                let same = |m: &Option<PhysicsMaterialRef>| match (m, material) {
                    (Some(a), Some(b)) => Arc::ptr_eq(a, b),
                    (a, b) => a.is_none() && b.is_none(),
                };
                let found = materials.list.iter().position(same).unwrap_or(materials.list.len());
                if found == materials.list.len() {
                    if found >= MAX_MATERIALS {
                        return Ok(false);
                    }
                    materials.list.push(material.clone());
                }
                *entry = found as u8;
            }
        }
        if materials.list.len() == 1 {
            return Ok(true);
        }

        let squares = self.sample_count as usize - 1;
        let bits = bits_for(materials.list.len());
        if bits > materials.bits {
            let old_bits = materials.bits;
            materials.indices.resize(Materials::indices_len(squares * squares, bits)?, 0);
            materials.bits = bits;
            // Backwards, so that no index is overwritten before it is read
            for square in (0..squares * squares).rev() {
                let index = materials.get(square, old_bits);
                materials.set(square, index);
            }
        }
        for dy in 0..size_y {
            for dx in 0..size_x {
                let index = remap[new_index(dx, dy)];
                materials.set(x + dx + (y + dy) * squares, index.into());
            }
        }
        Ok(true)
    }
}

/// Run by `cargo kani -p rustyjolt-physics`.
#[cfg(kani)]
mod proofs {
    use super::*;

    /// The index of a square comes back, and those of the other squares do not change.
    #[kani::proof]
    fn height_field_material_index() {
        let bits: u32 = kani::any();
        kani::assume((1..=32).contains(&bits));
        let mut materials = Materials { bits, ..Materials::default() };
        materials.indices = kani::any::<[u8; 17]>().to_vec(); // `indices_len(4, 32)`
        let (square, other, index): (usize, usize, u16) = (kani::any(), kani::any(), kani::any());
        kani::assume(square < 4 && other < 4 && square != other && index < 256 && u32::from(index) <= low_bits(bits));
        assert!(Materials::indices_len(4, bits).is_ok_and(|len| len <= 17));
        let before = materials.get(other, bits);
        materials.set(square, index);
        assert!(materials.get(square, bits) == index && materials.get(other, bits) == before);
        kani::cover!(bits == 32 && square == 3);
        kani::cover!(bits == 5 && index == 31);
    }
}
