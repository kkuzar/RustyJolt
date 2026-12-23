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

/// The buffer. All positions are in bits.
#[derive(Default)]
pub(super) struct Data {
    /// The bytes as little endian words, with one word more so that 2 words can be read at each position.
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
        let words = (0..len.div_ceil(4) + 1)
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
