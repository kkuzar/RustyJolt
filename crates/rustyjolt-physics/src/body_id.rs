// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::bits::invalid;
use rustyjolt_core::{Hash, hash64};
use rustyjolt_stream::{BinaryState, StreamIn, binary_state};
use std::cmp::Ordering;
use std::io::{Result, Write};

/// The ID of a body: its index in the array of bodies, and a sequence number that changes when the index is used again.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct BodyID(u32);

impl BodyID {
    /// The ID of no body, also the default. C++ calls it `cInvalidBodyID`.
    pub const INVALID: Self = Self(!0);
    /// The broad phase uses this bit.
    pub const BROAD_PHASE_BIT: u32 = 0x8000_0000;
    /// The maximum index, and the maximum number of bodies - 1.
    pub const MAX_BODY_INDEX: u32 = 0x7f_ffff;
    /// The maximum sequence number.
    pub const MAX_SEQUENCE_NUMBER: u8 = 0xff;
    /// The position of the sequence number in the ID.
    pub const SEQUENCE_NUMBER_SHIFT: u32 = 23;

    /// An ID from [`get_index_and_sequence_number`](Self::get_index_and_sequence_number).
    pub const fn new(id: u32) -> Self {
        debug_assert!(id & Self::BROAD_PHASE_BIT == 0 || id == Self::INVALID.0);
        Self(id)
    }

    /// An ID from an index and a sequence number.
    pub const fn with_sequence_number(index: u32, sequence_number: u8) -> Self {
        debug_assert!(index <= Self::MAX_BODY_INDEX);
        Self((sequence_number as u32) << Self::SEQUENCE_NUMBER_SHIFT | index)
    }

    /// The index in the array of bodies.
    pub const fn get_index(self) -> u32 {
        self.0 & Self::MAX_BODY_INDEX
    }

    /// The sequence number. A query can find a body that was removed: if another body already uses its index, the
    /// sequence number is different.
    pub const fn get_sequence_number(self) -> u8 {
        (self.0 >> Self::SEQUENCE_NUMBER_SHIFT) as u8
    }

    /// Both numbers in one.
    pub const fn get_index_and_sequence_number(self) -> u32 {
        self.0
    }

    /// If this is [`INVALID`](Self::INVALID).
    pub const fn is_invalid(self) -> bool {
        self.0 == Self::INVALID.0
    }
}

impl Default for BodyID {
    fn default() -> Self {
        Self::INVALID
    }
}

impl Hash for BodyID {
    fn get_hash(&self) -> u64 {
        self.0.get_hash()
    }
}

impl BinaryState for BodyID {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.0.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        let mut id = self.0;
        id.restore_binary_state(stream)?;
        if id & Self::BROAD_PHASE_BIT != 0 && id != Self::INVALID.0 {
            return Err(invalid("Not a BodyID"));
        }
        self.0 = id;
        Ok(())
    }
}

/// Two bodies.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[allow(missing_docs)]
pub struct BodyPair {
    pub body_a: BodyID,
    pub body_b: BodyID,
}

binary_state!(BodyPair { body_a, body_b });

impl BodyPair {
    /// The pair as C++ compares and hashes it on a little-endian machine: B is in the high half.
    pub const fn get_u64(self) -> u64 {
        (self.body_b.0 as u64) << 32 | self.body_a.0 as u64
    }
}

/// B decides first, then A.
impl Ord for BodyPair {
    fn cmp(&self, other: &Self) -> Ordering {
        self.get_u64().cmp(&other.get_u64())
    }
}

impl PartialOrd for BodyPair {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Hash for BodyPair {
    fn get_hash(&self) -> u64 {
        hash64(self.get_u64())
    }
}

/// Run by `cargo kani -p rustyjolt-physics`.
#[cfg(kani)]
mod proofs {
    use super::*;

    /// Index and sequence number come back, and never touch the bit of the broad phase or make an invalid ID.
    #[kani::proof]
    fn body_id_pack() {
        let (index, sequence_number): (u32, u8) = (kani::any(), kani::any());
        kani::assume(index <= BodyID::MAX_BODY_INDEX);
        let id = BodyID::with_sequence_number(index, sequence_number);
        assert!(id.get_index() == index && id.get_sequence_number() == sequence_number);
        assert!(id.get_index_and_sequence_number() & BodyID::BROAD_PHASE_BIT == 0 && !id.is_invalid());
        kani::cover!(index == BodyID::MAX_BODY_INDEX && sequence_number == BodyID::MAX_SEQUENCE_NUMBER);
    }

    /// Every valid ID consists of its index and sequence number only.
    #[kani::proof]
    fn body_id_unpack() {
        let value: u32 = kani::any();
        kani::assume(value & BodyID::BROAD_PHASE_BIT == 0);
        let id = BodyID::new(value);
        assert!(id.get_index() <= BodyID::MAX_BODY_INDEX);
        assert!(BodyID::with_sequence_number(id.get_index(), id.get_sequence_number()) == id);
    }

    /// Different pairs have different numbers.
    #[kani::proof]
    fn body_pair_u64() {
        let pair = BodyPair { body_a: BodyID(kani::any()), body_b: BodyID(kani::any()) };
        let value = pair.get_u64();
        assert!(value as u32 == pair.body_a.0 && (value >> 32) as u32 == pair.body_b.0);
    }
}
