// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::TriangleBlock;
use crate::AABox4;
use rustyjolt_math::half_float_conversion::{RoundingMode, from_float, to_float};
use rustyjolt_math::{HALF_FLT_MAX, UVec4, Vec4};
use std::array::from_fn;
use std::hint::black_box;

/// The size of a node: X of the lowest corners of 4 children as half floats, then Y and Z, the same for the highest
/// corners, and 4 properties.
pub(super) const NODE_SIZE: usize = 64;

/// The room for nodes that wait in a walk. C++: `StackSize`.
pub(super) const STACK_SIZE: usize = 128;
/// A node leaves 3 others on the stack and needs 4 places.
pub(super) const MAX_LEVELS: usize = (STACK_SIZE - 1) / 3;

/// The number of triangles of a place in a node without a child.
pub(super) const NO_CHILD: u32 = 15;
const OFFSET_BITS: u32 = 28;
pub(super) const OFFSET_MASK: u32 = (1 << OFFSET_BITS) - 1;

/// The properties of a node or a triangle block: where it is (a multiple of 4), and the number of triangles, 0 for a
/// node. `None` when there is too much data.
pub(super) fn pack_properties(offset: usize, num_triangles: usize) -> Option<u32> {
    let offset = u32::try_from(offset / 4).ok().filter(|&o| o <= OFFSET_MASK)?;
    Some(offset | (num_triangles as u32) << OFFSET_BITS)
}

/// The offset and the number of triangles.
#[inline(always)]
pub(super) fn unpack_properties(properties: u32) -> (usize, u32) {
    ((properties & OFFSET_MASK) as usize * 4, properties >> OFFSET_BITS)
}

/// A node whose children have these bounds. The properties of the children come later.
pub(super) fn encode_node(children: &[crate::AABox]) -> [u8; NODE_SIZE] {
    let mut node = [0; NODE_SIZE];
    for i in 0..4 {
        let half = |corner: usize| match children.get(i) {
            Some(b) if corner < 3 => from_float(b.min[corner], RoundingMode::ToNegInf),
            Some(b) => from_float(b.max[corner - 3], RoundingMode::ToPosInf),
            None => HALF_FLT_MAX,
        };
        for corner in 0..6 {
            node[8 * corner + 2 * i..][..2].copy_from_slice(&half(corner).to_le_bytes());
        }
        let properties = if i < children.len() { 0 } else { NO_CHILD << OFFSET_BITS };
        node[48 + 4 * i..][..4].copy_from_slice(&properties.to_le_bytes());
    }
    node
}

/// The properties of a child.
#[inline(always)]
pub(super) fn decode_property(node: &[u8; NODE_SIZE], child: u8) -> u32 {
    u32::from_le_bytes(node.as_chunks().0[12 + child as usize % 4])
}

/// The bounds of the children. `IS_SIMPLE` is the result of `is_simple_node`, for this node or for all nodes.
#[inline(always)]
pub(super) fn decode_bounds<const IS_SIMPLE: bool>(node: &[u8; NODE_SIZE]) -> AABox4 {
    if !IS_SIMPLE {
        return decode_any_bounds(node);
    }
    // The exponent has another bias in a float. C++ has an instruction for this conversion.
    const REBIAS: f32 = f32::from_bits((127 + 127 - 15) << 23);
    let halfs = node.as_chunks().0;
    let float = |i: usize| {
        let sign_exponent_mantissa = i32::from(i16::from_le_bytes(halfs[i])) << 13;
        f32::from_bits(sign_exponent_mantissa as u32 & 0x8fff_e000) * REBIAS
    };
    let float4 = |i: usize| Vec4::new(float(4 * i), float(4 * i + 1), float(4 * i + 2), float(4 * i + 3));
    // Without `from_fn`, which the compiler does not always inline
    AABox4 { min: [float4(0), float4(1), float4(2)], max: [float4(3), float4(4), float4(5)] }
}

fn decode_any_bounds(node: &[u8; NODE_SIZE]) -> AABox4 {
    let words = node.as_chunks().0;
    let word = |i: usize| u32::from_le_bytes(words[i]);
    let float4 = |i: usize| to_float(UVec4::new(word(2 * i), word(2 * i + 1), 0, 0));
    AABox4 { min: from_fn(float4), max: from_fn(|i| float4(i + 3)) }
}

/// Tests if a multiplication can convert all bounds: they are finite. On x86 a denormal number gives the right result too,
/// but is very slow.
pub(super) fn is_simple_node(node: &[u8; NODE_SIZE]) -> bool {
    node[..48].as_chunks().0.iter().all(|&half| {
        let (exponent, mantissa) = (u16::from_le_bytes(half) >> 10 & 31, u16::from_le_bytes(half) & 0x3ff);
        exponent != 31 && !(cfg!(target_arch = "x86_64") && exponent == 0 && mantissa != 0)
    })
}

/// The children of a node that a walk visits, from the last to the first one.
#[derive(Clone, Copy, Debug)]
#[repr(align(8))]
pub struct ChildrenToVisit {
    /// Their indices. Only the first `num` have a meaning.
    pub(super) order: [u8; 4],
    pub(super) num: u8,
    /// The same as `order[num - 1]`. The walk goes on with it, so it must be there early.
    pub(super) last: u8,
}

/// The children to visit for each set of bits.
const FROM_BITS: [ChildrenToVisit; 16] = {
    let mut table = [ChildrenToVisit { order: [0; 4], num: 0, last: 0 }; 16];
    let mut bits = 0;
    while bits < 16 {
        let mut child = 0;
        while child < 4 {
            if bits >> child & 1 != 0 {
                let entry = &mut table[bits];
                entry.order[entry.num as usize] = child;
                entry.num += 1;
                entry.last = child;
            }
            child += 1;
        }
        bits += 1;
    }
    table
};

impl ChildrenToVisit {
    /// The children for which `hits` is true. C++: `CountAndSortTrues`.
    #[inline(always)]
    pub fn from_hits(hits: UVec4) -> Self {
        // `black_box` puts the vector into memory. Without it the compiler calculates each component on its own.
        let hits = black_box(hits).store_int4();
        let pair = |i: usize| u64::from(hits[i]) | u64::from(hits[i + 1]) << 32;
        let bits = (pair(0) & 0x2_0000_0001) | (pair(2) & 0x8_0000_0004);
        let bits = (bits | bits >> 32) as usize % 16;
        FROM_BITS[bits]
    }

    /// The children whose distance is less than `max_distance`, the closest is the last one. Stores the distances in the same
    /// order. C++: `SortReverseAndStore`.
    #[inline(always)]
    pub fn from_distances(
        distances: Vec4,
        max_distance: f32,
        sorted_distances: &mut DistanceStack,
        stack_top: usize,
    ) -> Self {
        let mut distances = black_box(distances);
        let mut order = UVec4::new(0, 1, 2, 3);
        Vec4::sort4_reverse(&mut distances, &mut order);
        let num = Vec4::less(distances, Vec4::replicate(max_distance)).get_trues().count_ones() as usize;
        let last = order.get_w() as u8;
        if let Some(stack) = sorted_distances.0[stack_top % STACK_SIZE..].first_chunk_mut() {
            let distances = distances.reinterpret_as_int().shift_components4_minus(num);
            *stack = distances.store_int4().map(f32::from_bits);
        }
        let order = order.shift_components4_minus(num).store_int4().map(|i| i as u8);
        Self { order, num: num as u8, last }
    }
}

/// A distance for each node on the stack of a walk.
#[derive(Clone, Debug)]
pub struct DistanceStack([f32; STACK_SIZE]);

impl Default for DistanceStack {
    #[inline(always)]
    fn default() -> Self {
        Self([0.0; STACK_SIZE])
    }
}

impl DistanceStack {
    /// The distance of the node at this place of the stack.
    #[inline(always)]
    pub fn get(&self, stack_top: usize) -> f32 {
        self.0[stack_top % STACK_SIZE]
    }
}

/// Decides which parts of a tree a walk visits. Mark each function as `#[inline(always)]`.
pub trait TreeVisitor {
    /// Tells if the walk must stop.
    fn should_abort(&self) -> bool;

    /// Tells if the node that `visit_nodes` stored at this place of the stack is still of interest.
    #[inline(always)]
    fn should_visit_node(&self, _stack_top: usize) -> bool {
        true
    }

    /// Tells which children to visit. They go to the places of the stack from `stack_top` on.
    fn visit_nodes(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit;

    /// Visits the `num_triangles` triangles of a leaf.
    fn visit_triangles(&mut self, block: TriangleBlock<'_>, num_triangles: usize, block_id: u32);
}

/// The nodes that a walk still has to visit. After a visitor has stopped the walk in `visit_triangles`, the walk can go on,
/// and starts with the same triangles again.
#[derive(Clone, Debug)]
pub struct TreeWalk {
    /// Where they are. The place at the top is not up to date, `next` has its value.
    pub(super) stack: [u32; STACK_SIZE],
    pub(super) len: usize,
    pub(super) next: u32,
}

impl TreeWalk {
    #[inline(always)]
    pub(super) fn new(root_properties: u32) -> Self {
        Self { stack: [0; STACK_SIZE], len: 1, next: root_properties }
    }

    /// Tells if the walk is at its end. C++: `IsDoneWalking`.
    pub fn is_done(&self) -> bool {
        self.len == 0
    }
}
