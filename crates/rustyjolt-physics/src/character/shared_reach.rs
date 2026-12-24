// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The part of a character that queries read without its lock. `tests/loom_shared_reach.rs` includes this file.

use rustyjolt_core::sync::{AtomicU32, AtomicU64, Ordering};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{RVec3, Real, Vec3};

/// A box that tells nothing: no test that looks for a gap skips it, so the query asks the state under its lock.
pub fn no_box() -> AABox {
    AABox { min: Vec3::replicate(f32::NAN), max: Vec3::replicate(f32::NAN) }
}

/// The center of mass of a character and a box around it, which many queries read while they can change. A sequence
/// lock: the number is odd during a write, and a reader that sees it change does not use what it read.
pub struct SharedReach {
    sequence: AtomicU32,
    words: [AtomicU64; 6],
}

impl SharedReach {
    /// `bounds` is relative to `center_of_mass`.
    pub fn new(center_of_mass: RVec3, bounds: &AABox) -> Self {
        let shared = Self { sequence: AtomicU32::new(0), words: std::array::from_fn(|_| AtomicU64::new(0)) };
        shared.write(center_of_mass, bounds);
        shared
    }

    /// The caller must be the only writer.
    pub fn write(&self, center_of_mass: RVec3, bounds: &AABox) {
        let c = center_of_mass;
        #[cfg_attr(feature = "double-precision", allow(clippy::useless_conversion))] // `Real` is `f64`
        let [x, y, z] = [c[0], c[1], c[2]].map(|v| f64::from(v).to_bits());
        let pair = |low: f32, high: f32| u64::from(low.to_bits()) | u64::from(high.to_bits()) << 32;
        let words = [
            x,
            y,
            z,
            pair(bounds.min.get_x(), bounds.min.get_y()),
            pair(bounds.min.get_z(), bounds.max.get_x()),
            pair(bounds.max.get_y(), bounds.max.get_z()),
        ];
        let sequence = self.sequence.load(Ordering::Relaxed);
        self.sequence.store(sequence.wrapping_add(1), Ordering::Relaxed);
        // `Release`: who sees a new word also sees the odd number
        for (shared, word) in self.words.iter().zip(words) {
            shared.store(word, Ordering::Release);
        }
        self.sequence.store(sequence.wrapping_add(2), Ordering::Release);
    }

    /// The last write, or [`no_box`] during a write.
    pub fn read(&self) -> (RVec3, AABox) {
        let sequence = self.sequence.load(Ordering::Acquire);
        // `Acquire`: the number is not read again before the words
        let words: [u64; 6] = std::array::from_fn(|i| self.words[i].load(Ordering::Acquire));
        if sequence & 1 != 0 || self.sequence.load(Ordering::Relaxed) != sequence {
            return (RVec3::zero(), no_box());
        }
        let low = |word: u64| f32::from_bits(word as u32);
        let high = |word: u64| f32::from_bits((word >> 32) as u32);
        let position = |word: u64| f64::from_bits(word) as Real;
        let center_of_mass = RVec3::new(position(words[0]), position(words[1]), position(words[2]));
        let min = Vec3::new(low(words[3]), high(words[3]), low(words[4]));
        let max = Vec3::new(high(words[4]), low(words[5]), high(words[5]));
        (center_of_mass, AABox { min, max })
    }
}
