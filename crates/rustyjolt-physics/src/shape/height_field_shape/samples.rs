// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The range blocks, the height samples and the active edges, in one buffer with the bytes of C++.
//!
//! Other threads can read the buffer while one thread changes it, so it is made of `Relaxed` atomics. A read during an
//! edit gets old or new bits, so a wrong hit is possible but nothing else: all positions depend only on the sizes, which
//! never change.

use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};

/// The value of a range for a block without collision. C++ calls it `cNoCollisionValue16`.
pub(super) const NO_COLLISION_VALUE16: u16 = 0xffff;
/// The largest quantized height. C++ calls it `cMaxHeightValue16`.
pub(super) const MAX_HEIGHT_VALUE16: u16 = 0xfffe;

/// The number of range blocks before those of a grid level. C++ calls it `sGridOffsets`.
pub(super) fn grid_offset(level: u32) -> usize {
    ((1 << (2 * level)) - 1) / 3
}

/// The number of grids. C++ calls it `sGetMaxLevel`.
pub(super) fn max_level(num_blocks: usize) -> u32 {
    usize::BITS - (num_blocks - 1).leading_zeros()
}

/// The sizes in bytes of the range blocks, the samples and the active edges. C++ calls it `AllocateBuffers`.
pub(super) fn buffer_sizes(sample_count: usize, block_size: usize, bits: u32) -> [usize; 3] {
    let num_blocks = sample_count / block_size;
    let max_stride = (num_blocks + 1) >> 1;
    [
        16 * (grid_offset(max_level(num_blocks) - 1) + max_stride * max_stride),
        // A sample is read as 3 bytes, so there are 2 bytes more
        (sample_count * sample_count * bits as usize).div_ceil(8) + 2,
        ((sample_count - 1) * (sample_count - 1) * 3).div_ceil(8) + 1,
    ]
}

/// The number of words for a buffer of `len` bytes, with one more so that 2 words can be read at each position.
fn num_words(len: usize) -> usize {
    len.div_ceil(4) + 1
}

/// The buffer. All positions are in bits.
#[derive(Default)]
pub(super) struct Data {
    /// The bytes as little endian words, see [`num_words`].
    words: Box<[AtomicU32]>,
    /// The number of bytes, 0 without collision.
    len: usize,
    pub(super) samples: usize,
    pub(super) edges: usize,
}

impl Data {
    /// A buffer with the sizes of [`buffer_sizes`] and these bytes; missing bytes are 0.
    pub(super) fn new([ranges, samples, edges]: [usize; 3], bytes: &[u8]) -> Self {
        let len = ranges + samples + edges;
        let words = (0..num_words(len))
            .map(|i| {
                let byte = |k| bytes.get(4 * i + k).copied().unwrap_or(0);
                AtomicU32::new(u32::from_le_bytes(std::array::from_fn(byte)))
            })
            .collect();
        Self { words, len, samples: 8 * ranges, edges: 8 * (ranges + samples) }
    }

    pub(super) fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub(super) fn len(&self) -> usize {
        self.len
    }

    pub(super) fn bytes(&self) -> Vec<u8> {
        let mut bytes: Vec<u8> = self.words.iter().flat_map(|w| w.load(Relaxed).to_le_bytes()).collect();
        bytes.truncate(self.len);
        bytes
    }

    /// The 2 words that contain the bit `bit`, and its position in them.
    #[inline(always)]
    fn window(&self, bit: usize) -> (&[AtomicU32], u64, usize) {
        let words = &self.words[bit >> 5..(bit >> 5) + 2];
        let value = u64::from(words[0].load(Relaxed)) | u64::from(words[1].load(Relaxed)) << 32;
        (words, value, bit & 31)
    }

    /// The bits from `bit` on; the caller masks them.
    #[inline(always)]
    pub(super) fn get(&self, bit: usize) -> u32 {
        let (_, value, shift) = self.window(bit);
        (value >> shift) as u32
    }

    /// Replaces the bits of `mask` from `bit` on. Only one thread at a time may write.
    pub(super) fn set(&self, bit: usize, mask: u32, value: u32) {
        let (words, old, shift) = self.window(bit);
        let new = old & !(u64::from(mask) << shift) | u64::from(value) << shift;
        words[0].store(new as u32, Relaxed);
        words[1].store((new >> 32) as u32, Relaxed);
    }

    /// Calls `f` with the bits of `count` fields of `bits` bits each, from `bit` on; the caller masks them. Loads each
    /// word once.
    #[inline(always)]
    pub(super) fn for_each_field(&self, bit: usize, bits: u32, count: usize, mut f: impl FnMut(usize, u32)) {
        let mut word = bit >> 5;
        let mut buffer = u64::from(self.words[word].load(Relaxed)) >> (bit & 31);
        let mut available = 32 - (bit & 31) as u32;
        for i in 0..count {
            if available < bits {
                word += 1;
                buffer |= u64::from(self.words[word].load(Relaxed)) << available;
                available += 32;
            }
            f(i, buffer as u32);
            buffer >>= bits;
            available -= bits;
        }
    }

    /// The 4 words of a range block: 2 with the minima and 2 with the maxima.
    #[inline(always)]
    pub(super) fn range_words(&self, index: usize) -> [u32; 4] {
        let words: &[AtomicU32] = &self.words[4 * index..4 * index + 4];
        std::array::from_fn(|i| words[i].load(Relaxed))
    }

    /// One of the 4 ranges of a range block.
    #[inline(always)]
    pub(super) fn range(&self, index: usize, entry: usize) -> (u16, u16) {
        let words: &[AtomicU32] = &self.words[4 * index..4 * index + 4];
        let value = |i: usize| (words[i].load(Relaxed) >> (16 * (entry & 1))) as u16;
        (value(entry >> 1), value(2 + (entry >> 1)))
    }

    /// The 4 minima and then the 4 maxima of a range block.
    #[inline(always)]
    pub(super) fn range_block(&self, index: usize) -> [u16; 8] {
        let words = self.range_words(index);
        std::array::from_fn(|i| (words[i >> 1] >> (16 * (i & 1))) as u16)
    }

    /// Sets one of the 4 ranges of a range block.
    pub(super) fn set_range(&self, index: usize, entry: usize, min: u16, max: u16) {
        self.set(128 * index + 16 * entry, 0xffff, min.into());
        self.set(128 * index + 64 + 16 * entry, 0xffff, max.into());
    }
}

/// Run by `cargo kani -p rustyjolt-physics`.
#[cfg(kani)]
mod proofs {
    use super::super::HeightFieldShape;
    use super::*;

    /// A field of bits comes back, and no other bit changes.
    #[kani::proof]
    fn height_field_bits() {
        let data = Data::new([0, 12, 0], &kani::any::<[u8; 12]>());
        let (bit, bits, value, other): (usize, u32, u32, usize) = (kani::any(), kani::any(), kani::any(), kani::any());
        kani::assume((1..=16).contains(&bits) && bit <= 96 - bits as usize && other < 96);
        let mask = (1 << bits) - 1;
        kani::assume(value <= mask && !(bit..bit + bits as usize).contains(&other));
        let before = data.get(other) & 1;
        data.set(bit, mask, value);
        assert!(data.get(bit) & mask == value && data.get(other) & 1 == before);
        kani::cover!(bit == 31 && bits == 16);
        kani::cover!(bit + bits as usize == 96);
    }

    /// Reading many fields gives the same as reading each of them.
    #[kani::proof]
    fn height_field_many_fields() {
        let data = Data::new([0, 12, 0], &kani::any::<[u8; 12]>());
        let (bit, bits): (usize, u32) = (kani::any(), kani::any());
        kani::assume((1..=16).contains(&bits) && bit <= 96 - 4 * bits as usize);
        let mask = (1 << bits) - 1;
        let mut count = 0;
        data.for_each_field(bit, bits, 4, |i, value| {
            assert!(value & mask == data.get(bit + i * bits as usize) & mask);
            count += 1;
        });
        assert!(count == 4);
        kani::cover!(bit == 32 && bits == 16);
        kani::cover!(bit == 31 && bits == 1);
    }

    /// A range comes back, and the other ranges do not change.
    #[kani::proof]
    fn height_field_ranges() {
        let data = Data::new([32, 0, 0], &kani::any::<[u8; 32]>());
        let any_place = || (kani::any_where(|&i: &usize| i < 2), kani::any_where(|&i: &usize| i < 4));
        let (place, other) = (any_place(), any_place());
        let (min, max) = (kani::any(), kani::any());
        kani::assume(place != other);
        let before = data.range(other.0, other.1);
        data.set_range(place.0, place.1, min, max);
        let block = data.range_block(place.0);
        assert!(data.range(place.0, place.1) == (min, max) && data.range(other.0, other.1) == before);
        assert!((block[place.1], block[4 + place.1]) == (min, max));
        kani::cover!(place == (1, 3) && other == (0, 0));
    }

    /// Each sample and edge of a field with valid sizes is in the buffer. So damaged data cannot cause a panic.
    #[kani::proof]
    fn height_field_positions() {
        let mut shape = HeightFieldShape::empty();
        (shape.sample_count, shape.bits_per_sample) = (kani::any(), kani::any());
        let (count, bits) = (shape.sample_count as usize, usize::from(shape.bits_per_sample));
        // The limits of `check_sizes`
        kani::assume((4..=1 << 15).contains(&count) && (1..=16).contains(&bits));
        kani::assume(count * count * bits + 7 <= u32::MAX as usize);
        let [_, samples, edges] = buffer_sizes(count, 2, bits as u32);
        let ranges = kani::any_where(|&r: &usize| r < 1 << 32);
        let num_words = num_words(ranges + samples + edges);
        (shape.data.samples, shape.data.edges) = (8 * ranges, 8 * (ranges + samples));

        // `x + y * count` is each number below `count * count`. With both the solver takes too long
        let (sample, edge): (usize, usize) = (kani::any(), kani::any());
        kani::assume(sample < count * count && edge < (count - 1) * (count - 1));
        let position = shape.sample_bit(sample, 0);
        assert!((position >> 5) + 2 <= num_words && position + bits <= shape.data.edges);
        assert!((shape.data.edges + 3 * edge >> 5) + 2 <= num_words);
        kani::cover!(count == 1 << 15 && sample == count * count - 1);
    }

    /// The same for the ranges of the blocks.
    #[kani::proof]
    fn height_field_range_positions() {
        let num_blocks: usize = kani::any();
        kani::assume((2..=1 << 14).contains(&num_blocks));
        let [ranges, ..] = buffer_sizes(2 * num_blocks, 2, 1);
        let max_level = max_level(num_blocks);
        let (level, x, y): (u32, usize, usize) = (kani::any(), kani::any(), kani::any());
        // The stride of a level, as in the walk and in `block_offset_and_scale`
        kani::assume(level < max_level);
        let stride = (1 << level).min(num_blocks.div_ceil(2));
        kani::assume(x < stride && y < stride);
        assert!(16 * (grid_offset(level) + stride * y + x) + 16 <= ranges);
        assert!(level < max_level - 1 || stride == num_blocks.div_ceil(2));
        kani::cover!(num_blocks == 1 << 14 && level == max_level - 1 && x == stride - 1 && y == stride - 1);
    }
}
