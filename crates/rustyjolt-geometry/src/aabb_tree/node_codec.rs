// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::TriangleBlock;
use crate::AABox4;
use rustyjolt_math::half_float_conversion::{RoundingMode, from_float, to_float};
use rustyjolt_math::{HALF_FLT_MAX, UVec4, Vec4, lanes};
use std::array::from_fn;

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

/// A node in the form that a walk reads. It does not decode the bytes at each visit as C++ does, because without an
/// instruction for half floats that takes too long.
#[derive(Clone, Debug)]
pub(super) struct DecodedNode {
    /// The bounds of the children.
    pub bounds: AABox4,
    /// The properties of the children. For a node it is the index in the list of decoded nodes.
    pub properties: [u32; 4],
}

pub(super) fn decode_node(node: &[u8; NODE_SIZE]) -> DecodedNode {
    let words = node.as_chunks().0;
    let word = |i: usize| u32::from_le_bytes(words[i]);
    let float4 = |i: usize| to_float(UVec4::new(word(2 * i), word(2 * i + 1), 0, 0));
    let bounds = AABox4 { min: from_fn(float4), max: from_fn(|i| float4(i + 3)) };
    DecodedNode { bounds, properties: from_fn(|i| word(12 + i)) }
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
    /// The indices of the children, for a walk that is not of a [`crate::TriangleTree`]. The last one is visited first.
    #[inline(always)]
    pub fn as_slice(&self) -> &[u8] {
        &self.order[..usize::from(self.num) % 5]
    }

    /// The children for which `hits` is true: only the highest bit of a component counts.
    /// C++: `CountAndSortTrues`.
    #[inline(always)]
    pub fn from_hits(hits: UVec4) -> Self {
        FROM_BITS[lanes::get_trues(hits) as usize % 16]
    }

    /// The children whose distance is less than `max_distance`, the closest is the last one. Stores the distances in the same
    /// order. C++: `SortReverseAndStore`.
    #[inline(always)]
    pub fn from_distances(
        mut distances: Vec4,
        max_distance: f32,
        sorted_distances: &mut DistanceStack,
        stack_top: usize,
    ) -> Self {
        let num = lanes::get_trues(lanes::less(distances, Vec4::replicate(max_distance))).count_ones() as usize;
        let mut order = UVec4::new(0, 1, 2, 3);
        Vec4::sort4_reverse(&mut distances, &mut order);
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

/// Run by `cargo kani -Z stubbing -p rustyjolt-geometry`.
#[cfg(kani)]
mod proofs {
    use super::*;

    /// Properties give the offset and the number of triangles again, and only too large offsets fail.
    #[kani::proof]
    fn triangle_tree_properties() {
        let (offset, num_triangles): (usize, usize) = (kani::any(), kani::any());
        kani::assume(offset % 4 == 0 && num_triangles <= NO_CHILD as usize);
        match pack_properties(offset, num_triangles) {
            Some(p) => assert!(unpack_properties(p) == (offset, num_triangles as u32)),
            None => assert!(offset > OFFSET_MASK as usize * 4),
        }
        kani::cover!(offset == OFFSET_MASK as usize * 4 && num_triangles == 8);
        kani::cover!(pack_properties(offset, num_triangles).is_none());
    }

    /// The half floats of a node contain the bounds of its children.
    #[kani::proof]
    fn triangle_tree_node_bounds() {
        let corner = || rustyjolt_math::Vec3::new(kani::any(), kani::any(), kani::any());
        let child = crate::AABox { min: corner(), max: corner() };
        kani::assume((0..3).all(|i| child.min[i].is_finite() && child.max[i].is_finite()));
        let (place, axis): (usize, usize) = (kani::any(), kani::any());
        kani::assume(place < 4 && axis < 3);
        let mut children = [crate::AABox::default(); 4];
        children[place] = child;
        let node = decode_node(&encode_node(&children[..place + 1]));
        assert!(node.bounds.min[axis][place] <= child.min[axis] && child.max[axis] <= node.bounds.max[axis][place]);
        assert!((0..4).all(|i| unpack_properties(node.properties[i]) == (0, if i <= place { 0 } else { NO_CHILD })));
        kani::cover!(node.bounds.min[axis][place] < child.min[axis]);
    }

    /// The children come from far to near, only those that are near enough, with their distances. NaN does no harm.
    /// Kani does not know the vector instructions of `lanes`, so the proof uses the functions that they are equal to.
    #[kani::proof]
    #[kani::stub(lanes::less, Vec4::less)]
    #[kani::stub(lanes::get_trues, UVec4::get_trues)]
    fn children_from_distances() {
        let distances = Vec4::new(kani::any(), kani::any(), kani::any(), kani::any());
        let max_distance = kani::any();
        let mut stack = DistanceStack::default();
        let children = ChildrenToVisit::from_distances(distances, max_distance, &mut stack, 0);
        let num = usize::from(children.num);
        let order = children.order.map(usize::from);
        assert!(num <= 4 && children.as_slice().len() == num && (num == 0 || children.last == children.order[num - 1]));
        let (i, j): (usize, usize) = (kani::any(), kani::any());
        kani::assume(i < j && j < 4);
        assert!(j >= num || order[i] != order[j]);
        let k = kani::any_where(|&k: &usize| k < 4);
        assert!(k >= num || order[k] < 4);
        if (0..4).all(|i| !distances[i].is_nan()) {
            assert!(num == (0..4).filter(|&i| distances[i] < max_distance).count());
            assert!(j >= num || distances[order[j]] <= distances[order[i]]);
            assert!(k >= num || distances[order[k]] < max_distance && stack.get(k) == distances[order[k]]);
        }
        kani::cover!(num == 4 && order == [2, 3, 0, 1]);
        kani::cover!(num == 1 && k == 0);
    }

    /// Any place on the stack is safe, and a place that exists gets the distances.
    #[kani::proof]
    #[kani::stub(lanes::less, Vec4::less)]
    #[kani::stub(lanes::get_trues, UVec4::get_trues)]
    fn children_on_the_stack() {
        let (mut stack, stack_top) = (DistanceStack::default(), kani::any());
        ChildrenToVisit::from_distances(Vec4::new(1.0, 2.0, 3.0, 4.0), 9.0, &mut stack, stack_top);
        assert!(stack_top > STACK_SIZE - 4 || (0..4).all(|i| stack.get(stack_top + i) == 4.0 - i as f32));
        kani::cover!(stack_top == STACK_SIZE - 4);
        kani::cover!(stack_top > STACK_SIZE);
    }
}
