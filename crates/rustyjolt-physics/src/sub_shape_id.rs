// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::BodyID;
use rustyjolt_core::{HASH_SEED, Hash, hash_bytes};
use rustyjolt_stream::{BinaryState, StreamIn, binary_state};
use std::io::{Result, Write};

/// A path to an element of a compound shape, usually a triangle.
///
/// Each shape on the path takes as many bits as it needs, the outer shape the lowest ones. With 3 bits `A` for the
/// child of a compound, 2 bits `B` for the child of that child and 7 bits `C` for a triangle in its mesh, the ID is
/// `CCCCCCCBBAAA`. All bits that are not used are 1.
///
/// An ID becomes invalid when the structure of the shape changes, for example when a child is removed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct SubShapeID(u32);

impl SubShapeID {
    /// The number of bits in an ID.
    pub const MAX_BITS: u32 = u32::BITS;
    const EMPTY: u32 = !0;

    /// An ID from [`get_value`](Self::get_value). C++ calls it `SetValue`.
    pub const fn from_value(value: u32) -> Self {
        Self(value)
    }

    /// Takes the next `bits` bits, of the outer shape first. Returns them and the ID that remains.
    pub const fn pop_id(self, bits: u32) -> (u32, Self) {
        let mask_bits = ((1_u64 << bits) - 1) as u32;
        // The new bits on the left are 1, so that all bits are 1 when nothing remains
        let fill_bits = ((Self::EMPTY as u64) << (Self::MAX_BITS - bits)) as u32;
        (self.0 & mask_bits, Self((self.0 as u64 >> bits) as u32 | fill_bits))
    }

    /// The bits of the path.
    pub const fn get_value(self) -> u32 {
        self.0
    }

    /// If nothing remains of the path. An ID of only 1 bits also gives true, so use it only for assertions.
    pub const fn is_empty(self) -> bool {
        self.0 == Self::EMPTY
    }
}

impl Default for SubShapeID {
    fn default() -> Self {
        Self(Self::EMPTY)
    }
}

impl BinaryState for SubShapeID {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.0.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.0.restore_binary_state(stream)
    }
}

/// Makes a [`SubShapeID`] on the way from the outer shape to an element.
#[derive(Clone, Copy, Debug, Default)]
pub struct SubShapeIDCreator {
    id: SubShapeID,
    current_bit: u32,
}

impl SubShapeIDCreator {
    /// Adds the number of a child, which takes `bits` bits.
    #[must_use]
    pub const fn push_id(self, value: u32, bits: u32) -> Self {
        debug_assert!((value as u64) < 1 << bits);
        debug_assert!(self.current_bit + bits <= SubShapeID::MAX_BITS);
        // C++ shifts a `uint32`. That is undefined for 0 bits after a path of 32 bits, which must change nothing
        let mask = (((1_u64 << bits) - 1) << self.current_bit) as u32;
        let id = SubShapeID(self.id.0 & !mask | ((value as u64) << self.current_bit) as u32);
        Self { id, current_bit: self.current_bit + bits }
    }

    /// The ID of the path until now.
    pub const fn get_id(self) -> SubShapeID {
        self.id
    }

    /// The number of bits of the path until now.
    pub const fn get_num_bits_written(self) -> u32 {
        self.current_bit
    }
}

/// Two bodies and the elements of their shapes: the key of a contact. The order is that of the fields.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
#[allow(missing_docs)]
pub struct SubShapeIDPair {
    pub body1_id: BodyID,
    pub sub_shape_id1: SubShapeID,
    pub body2_id: BodyID,
    pub sub_shape_id2: SubShapeID,
}

binary_state!(SubShapeIDPair { body1_id, sub_shape_id1, body2_id, sub_shape_id2 });

impl Hash for SubShapeIDPair {
    fn get_hash(&self) -> u64 {
        let (body1, body2) =
            (self.body1_id.get_index_and_sequence_number(), self.body2_id.get_index_and_sequence_number());
        [body1, self.sub_shape_id1.0, body2, self.sub_shape_id2.0]
            .iter()
            .fold(HASH_SEED, |hash, value| hash_bytes(&value.to_le_bytes(), hash))
    }
}

/// Run by `cargo kani -p rustyjolt-physics`.
#[cfg(kani)]
mod proofs {
    use super::*;

    fn low_mask(bits: u32) -> u64 {
        (1 << bits) - 1
    }

    /// Any valid state: at most 32 bits written, and all bits above them are 1.
    fn any_creator() -> SubShapeIDCreator {
        let (current_bit, value): (u32, u32) = (kani::any(), kani::any());
        kani::assume(current_bit <= 32);
        kani::assume(u64::from(value) | low_mask(current_bit) == u64::from(u32::MAX));
        SubShapeIDCreator { id: SubShapeID(value), current_bit }
    }

    fn any_id(max_bits: u32) -> (u32, u32) {
        let (value, bits): (u32, u32) = (kani::any(), kani::any());
        kani::assume(bits <= max_bits);
        kani::assume(u64::from(value) <= low_mask(bits));
        (value, bits)
    }

    /// The first state is valid, so the proofs of one step are true for paths of every length.
    #[kani::proof]
    fn sub_shape_id_base() {
        let c = SubShapeIDCreator::default();
        assert!(c.get_num_bits_written() == 0 && c.get_id().is_empty());
    }

    /// A push gives a valid state, keeps the old bits, and the new bits are the value.
    #[kani::proof]
    fn sub_shape_id_push_step() {
        let old = any_creator();
        let (v, b) = any_id(32 - old.current_bit);
        let new = old.push_id(v, b);
        let (n, value) = (old.current_bit, u64::from(new.id.0));
        assert!(new.current_bit == n + b);
        assert!(value | low_mask(n + b) == u64::from(u32::MAX));
        assert!(value & low_mask(n) == u64::from(old.id.0) & low_mask(n));
        assert!((value >> n) & low_mask(b) == u64::from(v));
        kani::cover!(n == 32 && b == 0, "zero bits after a full path");
        kani::cover!(n == 0 && b == 32, "all bits in one id");
        kani::cover!(n == 7 && b == 9, "usual case");
    }

    /// The value and the remainder of every pop make the ID again.
    #[kani::proof]
    fn sub_shape_id_pop_step() {
        let id = SubShapeID(kani::any());
        let bits: u32 = kani::any();
        kani::assume(bits <= 32);
        let (v, rest) = id.pop_id(bits);
        assert!(u64::from(v) <= low_mask(bits));
        assert!(u64::from(rest.0) | low_mask(32 - bits) == u64::from(u32::MAX));
        assert!(((u64::from(rest.0) << bits) | u64::from(v)) as u32 == id.0);
        kani::cover!(bits == 0);
        kani::cover!(bits == 32);
    }

    /// Pops four pushed ids. Each remainder is the ID without the outer shapes.
    #[kani::proof]
    fn sub_shape_id_round_trip_4() {
        let (v0, b0) = any_id(32);
        let (v1, b1) = any_id(32 - b0);
        let (v2, b2) = any_id(32 - b0 - b1);
        let (v3, b3) = any_id(32 - b0 - b1 - b2);
        let e = SubShapeIDCreator::default();
        let id = e.push_id(v0, b0).push_id(v1, b1).push_id(v2, b2).push_id(v3, b3).get_id();

        let (p0, r0) = id.pop_id(b0);
        assert!(p0 == v0 && r0 == e.push_id(v1, b1).push_id(v2, b2).push_id(v3, b3).get_id());
        let (p1, r1) = r0.pop_id(b1);
        assert!(p1 == v1 && r1 == e.push_id(v2, b2).push_id(v3, b3).get_id());
        let (p2, r2) = r1.pop_id(b2);
        assert!(p2 == v2 && r2 == e.push_id(v3, b3).get_id());
        let (p3, r3) = r2.pop_id(b3);
        assert!(p3 == v3 && r3.is_empty());
        kani::cover!(b0 == 3 && b1 == 2 && b2 == 7 && b3 == 20);
    }
}
