// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::builder::{AABBTreeBuilder, Content};
use super::node_codec::*;
use super::triangle_codec::*;
use super::{TreeVisitor, TreeWalk, TriangleBlock, TriangleSplitter};
use crate::{AABox, IndexedTriangle};
use rustyjolt_math::{Float3, Vec4};
use std::array::from_fn;
use std::fmt;

// The header of the tree: the bounds (6 floats), the properties of the root and the number of bits of a block ID with 3
// bytes of padding. The offset and the scale of the vertices follow (6 floats), then all nodes, all leaves and the vertices.
const ROOT_PROPERTIES: usize = 24;
const BLOCK_ID_BITS: usize = 28;
const DECODER: usize = 32;
const HEADER_SIZE: usize = 56;

const MAX_TRIANGLES_PER_LEAF: usize = 8;

/// Tells why there is no tree.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TreeError {
    /// There are no triangles.
    NoTriangles,
    /// A leaf can have 1 to 8 triangles.
    InvalidMaxTrianglesPerLeaf,
    /// An index has no vertex, or a vertex or the size of the mesh is not finite.
    InvalidVertex,
    /// A node is so deep that a walk could need more room than it has. C++ has no test: some walks, depending on the order
    /// of the visits, write behind the end of an array. Others work, so C++ accepts such an extreme mesh.
    TooDeep,
    /// A material index, with the flags of the edges, has more than 8 bits.
    MaterialIndex,
    /// A leaf is too far from its vertices.
    TooManyTriangles,
    /// A node cannot tell where a child is.
    TooManyNodes,
    /// Saved bytes that are not a tree.
    InvalidData,
}

impl fmt::Display for TreeError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(match self {
            Self::NoTriangles => "Need triangles to create a mesh shape!",
            Self::InvalidMaxTrianglesPerLeaf => "Invalid max triangles per leaf",
            Self::InvalidVertex => "A triangle has no vertex, or it is not finite",
            Self::TooDeep => "Mesh is too deep",
            Self::MaterialIndex => "TriangleCodecIndexed8BitPackSOA4Flags: Material index doesn't fit in 8 bit",
            Self::TooManyTriangles => {
                "TriangleCodecIndexed8BitPackSOA4Flags: Offset to vertices doesn't fit. Too much data."
            }
            Self::TooManyNodes => "NodeCodecQuadTreeHalfFloat: Offset too large. Too much data.",
            Self::InvalidData => "The data of the mesh is damaged",
        })
    }
}

impl std::error::Error for TreeError {}

/// The triangles of a mesh in a tree with 4 children per node. In C++ this is a `ByteBuffer`, which `AABBTreeToBuffer`
/// fills.
#[derive(Clone, Debug)]
pub struct TriangleTree {
    /// The saved bytes and `WINDOW_SIZE` zeros, so that 256 vertices can be read everywhere.
    bytes: Vec<u8>,
    decoder: Decoder,
    nodes: Vec<DecodedNode>,
    /// The properties of the root, see `DecodedNode::properties`.
    root: u32,
}

fn read_u32(bytes: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(*bytes.get(at..)?.first_chunk()?))
}

fn write_u32(bytes: &mut [u8], at: usize, value: u32) {
    bytes[at..][..4].copy_from_slice(&value.to_le_bytes());
}

fn write_float3s(bytes: &mut [u8], at: usize, values: [Float3; 2]) {
    let floats = values.into_iter().flat_map(|v| [v.x, v.y, v.z]);
    floats.enumerate().for_each(|(i, v)| write_u32(bytes, at + 4 * i, v.to_bits()));
}

fn read_float3s(bytes: &[u8], at: usize) -> Option<[f32; 6]> {
    let mut floats = [0.0; 6];
    for (i, v) in floats.iter_mut().enumerate() {
        *v = f32::from_bits(read_u32(bytes, at + 4 * i)?);
    }
    Some(floats)
}

impl TriangleTree {
    /// Creates a tree with at most `max_triangles_per_leaf` triangles (1 to 8) per leaf. The material index of a triangle
    /// goes into its flags.
    pub fn new(
        vertices: &[Float3],
        triangles: &[IndexedTriangle],
        splitter: TriangleSplitter,
        max_triangles_per_leaf: usize,
        store_user_data: bool,
    ) -> Result<Self, TreeError> {
        if triangles.is_empty() {
            return Err(TreeError::NoTriangles);
        }
        if !(1..=MAX_TRIANGLES_PER_LEAF).contains(&max_triangles_per_leaf) {
            return Err(TreeError::InvalidMaxTrianglesPerLeaf);
        }
        let vertex =
            |i: u32| vertices.get(i as usize).filter(|v| v.x.is_finite() && v.y.is_finite() && v.z.is_finite());
        if triangles.iter().flat_map(|t| t.idx).any(|i| vertex(i).is_none()) {
            return Err(TreeError::InvalidVertex);
        }
        let builder = AABBTreeBuilder::build(vertices, triangles, splitter, max_triangles_per_leaf)?;

        let root_bounds = builder.nodes[0].bounds;
        let size = root_bounds.get_size();
        if !(size[0].is_finite() && size[1].is_finite() && size[2].is_finite()) {
            return Err(TreeError::InvalidVertex);
        }
        let mut bytes = vec![0; HEADER_SIZE];
        write_float3s(&mut bytes, 0, [root_bounds.min.store_float3(), root_bounds.max.store_float3()]);

        // An entry has the index of a node, the place of its properties and its level. The last one comes first.
        let mut nodes = vec![(0, ROOT_PROPERTIES, 1)];
        let mut leaves = Vec::new();
        while let Some((node, properties_at, level)) = nodes.pop() {
            let Content::Children(children) = builder.nodes[node].content else {
                leaves.push((node, properties_at));
                continue;
            };
            if level > MAX_LEVELS {
                return Err(TreeError::TooDeep);
            }
            let start = bytes.len();
            write_u32(&mut bytes, properties_at, pack_properties(start, 0).ok_or(TreeError::TooManyNodes)?);

            let children = builder.get_4_children(children);
            let bounds: Vec<AABox> = children.iter().map(|&c| builder.nodes[c].bounds).collect();
            bytes.extend(encode_node(&bounds));
            for (i, &child) in children.iter().enumerate().rev() {
                let properties_at = start + 48 + 4 * i;
                match builder.nodes[child].content {
                    Content::Children(_) => nodes.push((child, properties_at, level + 1)),
                    Content::Triangles(..) => leaves.push((child, properties_at)),
                }
            }
        }

        // The vertices in the order of their first use. A leaf can use the 256 that start at its first vertex, so a vertex
        // that is too far back is stored again.
        let mut used_vertices: Vec<u32> = Vec::new();
        let mut vertex_map = vec![u32::MAX; vertices.len()];
        let mut headers = Vec::with_capacity(leaves.len());
        let mut highest_block = 0;
        while let Some((node, properties_at)) = leaves.pop() {
            let Content::Triangles(begin, count) = builder.nodes[node].content else { continue };
            let triangles = &builder.triangles[begin..][..count];
            let start = bytes.len();
            highest_block = start / 4;
            write_u32(&mut bytes, properties_at, pack_properties(start, count).ok_or(TreeError::TooManyNodes)?);

            let first_vertex = (used_vertices.len() + 3 * count).saturating_sub(256).min(used_vertices.len());
            headers.push((start, first_vertex, if store_user_data { count.div_ceil(4) } else { 0 }));
            bytes.extend([0; 4]);

            for group in triangles.chunks(4) {
                for vertex in 0..3 {
                    for i in 0..4 {
                        // The triangles that fill the group are degenerate
                        let index = group.get(i).map_or(triangles[count - 1].idx[0], |t| t.idx[vertex]);
                        let mapped = &mut vertex_map[index as usize];
                        if *mapped == u32::MAX || (*mapped as usize) < first_vertex {
                            *mapped = used_vertices.len() as u32;
                            used_vertices.push(index);
                        }
                        let offset = *mapped as usize - first_vertex;
                        debug_assert!(offset < 256);
                        bytes.push(offset as u8);
                    }
                }
                for i in 0..4 {
                    let flags = group.get(i).map_or(0, |t| t.material_index);
                    bytes.push(u8::try_from(flags).map_err(|_| TreeError::MaterialIndex)?);
                }
            }
            if store_user_data {
                bytes.extend(triangles.iter().flat_map(|t| t.user_data.to_le_bytes()));
            }
        }
        bytes[BLOCK_ID_BITS] = (usize::BITS - highest_block.leading_zeros()) as u8;

        let vertices_start = bytes.len();
        for (start, first_vertex, num_groups) in headers {
            let offset = vertices_start - start + first_vertex * VERTEX_SIZE;
            write_u32(&mut bytes, start, pack_block_header(offset, num_groups).ok_or(TreeError::TooManyTriangles)?);
        }

        bytes.reserve_exact(used_vertices.len() * VERTEX_SIZE + WINDOW_SIZE);
        let (offset, scale, vertex_bytes) = encode_vertices(used_vertices.iter().map(|&v| vertices[v as usize]));
        write_float3s(&mut bytes, DECODER, [offset.store_float3(), scale.store_float3()]);
        bytes.extend(vertex_bytes);
        // The only possible error: the size is so near to the highest float that a decoded vertex is not finite
        Self::restore(bytes).map_err(|_| TreeError::InvalidVertex)
    }

    /// Creates a tree from the bytes of [`TriangleTree::as_bytes`]. Bytes from a damaged file give an error, or a tree with
    /// other triangles.
    pub fn restore(bytes: Vec<u8>) -> Result<Self, TreeError> {
        let (root, nodes) = decode_nodes(&bytes).ok_or(TreeError::InvalidData)?;
        let floats = read_float3s(&bytes, DECODER).ok_or(TreeError::InvalidData)?.map(Vec4::replicate);
        let decoder = Decoder { offset: from_fn(|i| floats[i]), scale: from_fn(|i| floats[i + 3]) };
        let mut bytes = bytes;
        bytes.resize(bytes.len() + WINDOW_SIZE, 0);
        Ok(Self { bytes, decoder, nodes, root })
    }

    /// The bytes to save, the same as in C++.
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.bytes.len() - WINDOW_SIZE]
    }

    /// The bounds of all triangles.
    pub fn get_bounds(&self) -> AABox {
        let [min_x, min_y, min_z, max_x, max_y, max_z] = read_float3s(&self.bytes, 0).unwrap_or_default();
        AABox::new(Float3::new(min_x, min_y, min_z).into(), Float3::new(max_x, max_y, max_z).into())
    }

    /// The number of bits of a block ID. C++: `sTriangleBlockIDBits`.
    #[inline]
    pub fn get_triangle_block_id_bits(&self) -> u32 {
        self.bytes[BLOCK_ID_BITS].into()
    }

    /// The leaf with an ID that `visit_triangles` got. A wrong ID gives `None` or a leaf with any content.
    /// C++: `sGetTriangleBlockStart`.
    #[inline(always)]
    pub fn get_triangle_block(&self, block_id: u32) -> Option<TriangleBlock<'_>> {
        TriangleBlock::new(&self.decoder, &self.bytes, (block_id as usize).saturating_mul(4))
    }

    /// Starts a walk for [`TriangleTree::continue_walk`].
    #[inline(always)]
    pub fn start_walk(&self) -> TreeWalk {
        TreeWalk::new(self.root)
    }

    /// Visits all parts of the tree that the visitor wants to see. C++: `WalkTree`.
    #[inline(always)]
    pub fn walk(&self, visitor: &mut impl TreeVisitor) {
        self.continue_walk(&mut self.start_walk(), visitor);
    }

    /// As [`TriangleTree::walk`], for a visitor that stops and goes on later.
    #[inline(always)]
    pub fn continue_walk(&self, walk: &mut TreeWalk, visitor: &mut impl TreeVisitor) {
        while walk.len > 0 {
            let top = walk.len - 1;
            let below = walk.stack[top.wrapping_sub(1) % STACK_SIZE];
            let mut after = (top, below);
            let (offset, num_triangles) = unpack_properties(walk.next);
            if num_triangles == 0 {
                // Both are always `Some`
                let node = self.nodes.get(walk.next as usize);
                if let (Some(node), Some(stack)) = (node, walk.stack[top % STACK_SIZE..].first_chunk_mut()) {
                    let children = visitor.visit_nodes(&node.bounds, top);
                    *stack = children.order.map(|child| node.properties[child as usize % 4]);
                    let last = node.properties[children.last as usize % 4];
                    after = (top + children.num as usize, if children.num == 0 { below } else { last });
                }
            } else if num_triangles != NO_CHILD
                && let Some(block) = TriangleBlock::new(&self.decoder, &self.bytes, offset)
            {
                visitor.visit_triangles(block, num_triangles as usize, walk.next & OFFSET_MASK);
                if visitor.should_abort() {
                    return; // With the same `next`
                }
            }
            (walk.len, walk.next) = after;
            if visitor.should_abort() {
                return;
            }
            while walk.len > 0 && !visitor.should_visit_node(walk.len - 1) {
                walk.len -= 1;
                walk.next = walk.stack[walk.len.wrapping_sub(1) % STACK_SIZE];
            }
        }
    }
}

/// The end of the last vertex of a leaf, or `None` when a part of the leaf is not in the bytes.
fn check_leaf(bytes: &[u8], offset: usize, num_triangles: usize) -> Option<usize> {
    let (to_vertices, to_user_data) = unpack_block_header(read_u32(bytes, offset)?);
    let (groups, _) = bytes.get(offset + 4..)?.as_chunks::<GROUP_SIZE>();
    let highest_vertex = groups.get(..num_triangles.div_ceil(4))?.iter().flat_map(|g| &g[..12]).max()?;
    let size = if to_user_data == 0 { 0 } else { 4 + GROUP_SIZE * to_user_data + 4 * num_triangles };
    (offset + size <= bytes.len()).then_some(offset + to_vertices + (usize::from(*highest_vertex) + 1) * VERTEX_SIZE)
}

/// Decodes the nodes. Returns the properties of the root and the nodes, or `None` when a walk would not end or not find each
/// node and leaf.
fn decode_nodes(bytes: &[u8]) -> Option<(u32, Vec<DecodedNode>)> {
    let (bounds, decoder) = (read_float3s(bytes, 0)?, read_float3s(bytes, DECODER)?);
    let valid = |ok: bool| ok.then_some(());
    valid(bounds.iter().all(|v| v.is_finite()) && (0..3).all(|i| bounds[i] <= bounds[i + 3]))?;
    // The highest vertex is finite only when the offset, the scale and all other vertices are
    valid((0..3).all(|i| decoder[i + 3] >= 0.0 && (COMPONENT_MASK as f32 * decoder[i + 3] + decoder[i]).is_finite()))?;

    let mut root = read_u32(bytes, ROOT_PROPERTIES)?;
    let (mut nodes, mut highest_block, mut end) = (Vec::<DecodedNode>::new(), 0, 0);
    // An entry has the properties, the parent and the place in it, and the level
    let mut todo = vec![(root, None, 1)];
    while let Some((properties, parent, level)) = todo.pop() {
        let (offset, num_triangles) = unpack_properties(properties);
        if num_triangles == 0 {
            // The level excludes loops, the number of nodes excludes nodes with many parents
            let index = nodes.len();
            valid(level <= MAX_LEVELS && index < bytes.len() / NODE_SIZE)?;
            let node = decode_node(bytes.get(offset..)?.first_chunk()?);
            for (i, &child) in node.properties.iter().enumerate().rev() {
                if unpack_properties(child).1 != NO_CHILD {
                    todo.push((child, Some((index, i)), level + 1));
                }
            }
            nodes.push(node);
            match parent {
                Some((parent, i)) => nodes[parent].properties[i] = index as u32,
                None => root = 0,
            }
        } else {
            let num_triangles = num_triangles as usize;
            valid(num_triangles <= MAX_TRIANGLES_PER_LEAF)?;
            highest_block = highest_block.max(offset / 4);
            end = end.max(check_leaf(bytes, offset, num_triangles)?);
        }
    }
    // The last vertex is at the end
    valid(end == bytes.len())?;
    valid(u32::from(bytes[BLOCK_ID_BITS]) == usize::BITS - highest_block.leading_zeros())?;
    Some((root, nodes))
}

/// Run by `cargo kani -Z stubbing -p rustyjolt-geometry`.
#[cfg(kani)]
mod proofs {
    use super::*;

    /// A leaf in damaged bytes gives an error or an end, never a panic. The walk over the nodes needs too much memory for
    /// Kani: `tests/hostile_triangle_tree.rs` damages whole trees.
    #[kani::proof]
    #[kani::unwind(26)]
    fn triangle_tree_leaf_of_any_bytes() {
        let bytes: [u8; 4 + 2 * GROUP_SIZE + 4] = kani::any();
        let (len, offset): (usize, usize) = (kani::any(), kani::any());
        let num_triangles = kani::any_where(|n| (1..=MAX_TRIANGLES_PER_LEAF).contains(n));
        // As `unpack_properties` gives it
        kani::assume(len <= bytes.len() && offset <= OFFSET_MASK as usize * 4 && offset % 4 == 0);
        let end = check_leaf(&bytes[..len], offset, num_triangles);
        assert!(end.is_none_or(|end| end >= offset + VERTEX_SIZE && offset + 4 + GROUP_SIZE <= len));
        kani::cover!(end.is_some() && num_triangles == 8);
    }
}
