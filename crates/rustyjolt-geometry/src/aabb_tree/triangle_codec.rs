// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{AABox, IndexedTriangle, IndexedTriangleNoMaterial, ray_triangle4};
use rustyjolt_math::{Float3, UVec4, Vec3, Vec4, lanes};
use std::array::from_fn;

// A leaf has a header (4 bytes), a group for each 4 triangles and, optionally, 4 bytes of user data per triangle.

/// The size of 4 triangles: the first vertex of each as an index of 8 bits, the second, the third, and the flags.
pub(super) const GROUP_SIZE: usize = 16;
/// The size of a vertex.
pub(super) const VERTEX_SIZE: usize = 8;
/// The size of all vertices that an index can reach.
pub(super) const WINDOW_SIZE: usize = 256 * VERTEX_SIZE;

const COMPONENT_BITS: u32 = 21;
pub(super) const COMPONENT_MASK: u32 = (1 << COMPONENT_BITS) - 1;
const OFFSET_TO_VERTICES_BITS: u32 = 29;
const OFFSET_TO_VERTICES_MASK: u32 = (1 << OFFSET_TO_VERTICES_BITS) - 1;

/// The header of a leaf: how far the vertices are behind it (a multiple of 4), and the number of groups before the
/// user data, 0 without user data. `None` when there is too much data.
pub(super) fn pack_block_header(offset_to_vertices: usize, groups_before_user_data: usize) -> Option<u32> {
    let offset = u32::try_from(offset_to_vertices / 4).ok().filter(|&o| o <= OFFSET_TO_VERTICES_MASK)?;
    Some(offset | (groups_before_user_data as u32) << OFFSET_TO_VERTICES_BITS)
}

/// The offset to the vertices, and the number of groups before the user data.
#[inline(always)]
pub(super) fn unpack_block_header(header: u32) -> (usize, usize) {
    ((header & OFFSET_TO_VERTICES_MASK) as usize * 4, (header >> OFFSET_TO_VERTICES_BITS) as usize)
}

/// X and the lower part of Y, then Z and the upper part of Y.
fn pack_vertex([x, y, z]: [u32; 3]) -> [u32; 2] {
    debug_assert!(x <= COMPONENT_MASK && y <= COMPONENT_MASK && z <= COMPONENT_MASK);
    [x | y << COMPONENT_BITS, z | y >> (32 - COMPONENT_BITS) << COMPONENT_BITS]
}

/// X, Y and Z of 4 packed vertices.
#[inline(always)]
fn unpack_vertices(c1: UVec4, c2: UVec4) -> [UVec4; 3] {
    let mask = UVec4::replicate(COMPONENT_MASK);
    let y_high = c2.logical_shift_right::<COMPONENT_BITS>().logical_shift_left::<{ 32 - COMPONENT_BITS }>();
    [UVec4::and(c1, mask), UVec4::or(c1.logical_shift_right::<COMPONENT_BITS>(), y_high), UVec4::and(c2, mask)]
}

/// Turns vertices into numbers of 21 bits per axis, relative to their bounds.
struct Quantizer {
    bounds: AABox,
    scale: Vec3,
}

impl Quantizer {
    fn new(vertices: impl Iterator<Item = Float3>) -> Self {
        let mut bounds = AABox::default();
        vertices.for_each(|v| bounds.encapsulate(v.into()));
        let scale = Vec3::replicate(COMPONENT_MASK as f32) / Vec3::max(bounds.get_size(), Vec3::replicate(1.0e-20));
        Self { bounds, scale }
    }

    fn quantize(&self, v: Float3) -> [u32; 3] {
        let v = ((Vec3::from(v) - self.bounds.min) * self.scale + Vec3::replicate(0.5)).to_int();
        [v.get_x(), v.get_y(), v.get_z()]
    }
}

/// Encodes `vertices`. Returns the offset and the scale to decode them, and the bytes.
pub(super) fn encode_vertices(
    vertices: impl Iterator<Item = Float3> + Clone,
) -> (Vec3, Vec3, impl Iterator<Item = u8>) {
    let quantizer = Quantizer::new(vertices.clone());
    let (offset, scale) = (quantizer.bounds.min, quantizer.bounds.get_size() / Vec3::replicate(COMPONENT_MASK as f32));
    let bytes = vertices.flat_map(move |v| pack_vertex(quantizer.quantize(v))).flat_map(u32::to_le_bytes);
    (offset, scale, bytes)
}

/// Finds triangles that would become degenerate in a [`TriangleTree`](super::TriangleTree).
pub struct ValidationContext<'a> {
    vertices: &'a [Float3],
    quantizer: Quantizer,
}

impl<'a> ValidationContext<'a> {
    /// `triangles` are all triangles of the mesh. Indices without a vertex are ignored.
    pub fn new(triangles: &[IndexedTriangle], vertices: &'a [Float3]) -> Self {
        let used = triangles.iter().flat_map(|t| t.idx).filter_map(|i| vertices.get(i as usize).copied());
        Self { vertices, quantizer: Quantizer::new(used) }
    }

    /// Tests if two vertices of the triangle become the same. Not when an index has no vertex: `TriangleTree::new` gives the
    /// error for it.
    pub fn is_degenerate(&self, triangle: &IndexedTriangleNoMaterial) -> bool {
        let [Some(a), Some(b), Some(c)] =
            triangle.idx.map(|i| self.vertices.get(i as usize).map(|&v| self.quantizer.quantize(v)))
        else {
            return false;
        };
        a == b || b == c || a == c
    }
}

/// The offset and the scale of the vertices, for each axis. C++: `DecodingContext`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Decoder {
    pub offset: [Vec4; 3],
    pub scale: [Vec4; 3],
}

/// Triangle `i` of 4.
#[inline(always)]
fn get_triangle(vertices: &[[Vec4; 3]; 3], i: usize) -> [Vec3; 3] {
    let vertex = |v: &[Vec4; 3]| Vec3::new(v[0][i], v[1][i], v[2][i]);
    [vertex(&vertices[0]), vertex(&vertices[1]), vertex(&vertices[2])]
}

/// A leaf of a [`TriangleTree`](super::TriangleTree).
#[derive(Clone, Copy)]
pub struct TriangleBlock<'a> {
    decoder: &'a Decoder,
    groups: &'a [[u8; GROUP_SIZE]],
    vertices: &'a [[u8; VERTEX_SIZE]; 256],
    /// Empty without user data.
    user_data: &'a [u8],
}

impl<'a> TriangleBlock<'a> {
    /// The leaf that starts at `offset`. `None` when it does not fit in the bytes.
    #[inline(always)]
    pub(super) fn new(decoder: &'a Decoder, bytes: &'a [u8], offset: usize) -> Option<Self> {
        let (header, rest) = bytes.get(offset..)?.split_first_chunk()?;
        let (to_vertices, to_user_data) = unpack_block_header(u32::from_le_bytes(*header));
        let window = bytes.get(offset + to_vertices..)?.first_chunk::<WINDOW_SIZE>()?;
        let vertices = window.as_chunks().0.first_chunk()?;
        let user_data = if to_user_data == 0 { &[] } else { rest.get(to_user_data * GROUP_SIZE..)? };
        Some(Self { decoder, groups: rest.as_chunks().0, vertices, user_data })
    }

    /// X, Y and Z of a vertex (0 to 2) of 4 triangles.
    #[inline(always)]
    fn decode(&self, group: &[u8; GROUP_SIZE], vertex: usize) -> [Vec4; 3] {
        let packed = |i: usize| self.vertices[group[4 * vertex + i] as usize];
        let packed = [packed(0), packed(1), packed(2), packed(3)];
        let c1 = packed.map(|v| u32::from_le_bytes([v[0], v[1], v[2], v[3]]));
        let c2 = packed.map(|v| u32::from_le_bytes([v[4], v[5], v[6], v[7]]));
        let v = unpack_vertices(UVec4::load_int4(&c1), UVec4::load_int4(&c2));
        from_fn(|i| Vec4::fused_multiply_add(lanes::to_float(v[i]), self.decoder.scale[i], self.decoder.offset[i]))
    }

    /// X, Y and Z of all vertices of 4 triangles.
    #[inline(always)]
    fn decode_group(&self, group: &[u8; GROUP_SIZE]) -> [[Vec4; 3]; 3] {
        [self.decode(group, 0), self.decode(group, 1), self.decode(group, 2)]
    }

    /// Calls `f` with the index, the vertices and the flags of each of the `num_triangles` triangles, until it returns
    /// false. C++: `Unpack`, which decodes all of them before the first one is used.
    #[inline(always)]
    pub fn for_each(&self, num_triangles: usize, mut f: impl FnMut(usize, &[Vec3; 3], u8) -> bool) {
        for (g, group) in self.groups.iter().take(num_triangles.div_ceil(4)).enumerate() {
            let vertices = self.decode_group(group);
            for i in 0..(num_triangles - 4 * g).min(4) {
                if !f(4 * g + i, &get_triangle(&vertices, i), group[12 + i]) {
                    return;
                }
            }
        }
    }

    /// The fraction of the closest hit of a ray, and the index of that triangle. The fraction is `closest` when no hit
    /// is closer.
    #[inline(always)]
    pub fn test_ray(&self, origin: Vec3, direction: Vec3, num_triangles: usize, closest: f32) -> (f32, u32) {
        let mut closest = Vec4::replicate(closest);
        let mut closest_idx = UVec4::zero();
        let mut idx = UVec4::new(0, 1, 2, 3);
        for group in self.groups.iter().take(num_triangles.div_ceil(4)) {
            let [v0, v1, v2] = from_fn(|vertex| self.decode(group, vertex));
            let distance = ray_triangle4(origin, direction, &v0, &v1, &v2);
            let smaller = Vec4::less(distance, closest);
            closest = Vec4::select(closest, distance, smaller);
            closest_idx = UVec4::select(closest_idx, idx, smaller);
            idx += UVec4::replicate(4);
        }
        Vec4::sort4(&mut closest, &mut closest_idx);
        (closest.get_x(), closest_idx.get_x())
    }

    /// The vertices of one triangle. `None` when there is no such triangle.
    pub fn get_triangle(&self, index: usize) -> Option<[Vec3; 3]> {
        Some(get_triangle(&self.decode_group(self.groups.get(index / 4)?), index % 4))
    }

    /// The flags of one triangle. `None` when there is no such triangle.
    pub fn get_flags(&self, index: usize) -> Option<u8> {
        Some(self.groups.get(index / 4)?[12 + index % 4])
    }

    /// The user data of one triangle, 0 when there is none.
    pub fn get_user_data(&self, index: usize) -> u32 {
        self.user_data.as_chunks().0.get(index).map_or(0, |&v| u32::from_le_bytes(v))
    }
}

/// Run by `cargo kani -Z stubbing -p rustyjolt-geometry`.
#[cfg(kani)]
mod proofs {
    use super::*;

    /// A header gives the offset and the number of groups again, and only too large offsets fail.
    #[kani::proof]
    fn triangle_tree_block_header() {
        let (offset, groups): (usize, usize) = (kani::any(), kani::any());
        kani::assume(offset % 4 == 0 && groups <= 7);
        match pack_block_header(offset, groups) {
            Some(h) => assert!(unpack_block_header(h) == (offset, groups)),
            None => assert!(offset > OFFSET_TO_VERTICES_MASK as usize * 4),
        }
        kani::cover!(offset == OFFSET_TO_VERTICES_MASK as usize * 4 && groups == 2);
        kani::cover!(pack_block_header(offset, groups).is_none());
    }

    /// Unpacking gives the components of each packed vertex again.
    #[kani::proof]
    fn triangle_tree_vertex() {
        let v: [u32; 3] = kani::any();
        kani::assume(v[0] <= COMPONENT_MASK && v[1] <= COMPONENT_MASK && v[2] <= COMPONENT_MASK);
        let [c1, c2] = pack_vertex(v);
        let unpacked = unpack_vertices(UVec4::replicate(c1), UVec4::replicate(c2));
        for (component, lanes) in v.into_iter().zip(unpacked) {
            assert!(lanes == UVec4::replicate(component));
        }
        kani::cover!(v == [COMPONENT_MASK; 3]);
        kani::cover!(v == [1, 1 << 11, 0], "the lowest bit of Y in the second word");
    }

    /// No function of a leaf panics, for any bytes, any place and any triangle.
    #[kani::proof]
    #[kani::stub(lanes::to_float, UVec4::to_float)]
    fn triangle_block_of_any_bytes() {
        let bytes: [u8; WINDOW_SIZE + 28] = kani::any();
        let decoder = Decoder { offset: [Vec4::zero(); 3], scale: [Vec4::zero(); 3] };
        let (offset, index): (usize, usize) = (kani::any(), kani::any());
        let block = TriangleBlock::new(&decoder, &bytes, offset);
        if let Some(block) = block {
            assert!(block.get_triangle(index).is_some() == block.get_flags(index).is_some());
            block.get_user_data(index);
        }
        kani::cover!(block.is_some_and(|b| !b.user_data.is_empty() && b.get_flags(5) == Some(7)));
        kani::cover!(block.is_none() && offset == 0);
    }
}
