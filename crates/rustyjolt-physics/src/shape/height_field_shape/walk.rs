// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The walk over the grids of ranges to the triangles of the blocks. C++ calls it `DecodingContext`.

use super::HeightFieldShape;
use super::samples::{grid_offset, max_level};
use rustyjolt_geometry::{AABox4, ChildrenToVisit};
use rustyjolt_math::{UVec4, Vec3, Vec4};

/// The places of the stack. A walk goes down at most 14 grids, with 3 places each.
const STACK_SIZE: usize = 128;
/// The bits of X and of Y in the properties of a node; the level is above them.
const NUM_BITS_XY: u32 = 14;
const MASK_BITS_XY: u32 = (1 << NUM_BITS_XY) - 1;
const LEVEL_SHIFT: u32 = 2 * NUM_BITS_XY;
/// The bounds of a range without collision are inside out with this value. C++ calls it `cLargeFloat`.
const LARGE_FLOAT: f32 = 1.0e15;
/// The samples of a block of 8 and one row and column of the next blocks are 81. A power of 2 makes an index cheap.
const MAX_VERTICES: usize = 128;

/// The visitors of C++. Mark each function as `#[inline(always)]`.
pub(super) trait HeightFieldVisitor {
    fn should_abort(&self) -> bool;

    /// Tells if the range that `visit_ranges` stored at this place of the stack is still of interest.
    #[inline(always)]
    fn should_visit(&self, _stack_top: usize) -> bool {
        true
    }

    /// Tells which of 4 boxes to visit. A box without collision is inside out in `y`.
    fn visit_ranges(&mut self, bounds: &AABox4, stack_top: usize) -> ChildrenToVisit;

    /// A triangle of the square at `x`, `y`: `triangle` is 0 for the lower one.
    fn visit_triangle(&mut self, x: u32, y: u32, triangle: u32, v0: Vec3, v1: Vec3, v2: Vec3);
}

/// The nodes that are not visited yet. After a visitor has stopped, the walk can go on with the block it was in.
pub(super) struct Walk {
    stack: [u32; STACK_SIZE],
    len: usize,
}

impl Default for Walk {
    #[inline(always)]
    fn default() -> Self {
        // The root: level 0, x 0, y 0
        Self { stack: [0; STACK_SIZE], len: 1 }
    }
}

impl Walk {
    /// Tells if the walk is at its end. C++: `IsDoneWalking`.
    pub(super) fn is_done(&self) -> bool {
        self.len == 0
    }

    /// C++: `WalkHeightField`.
    #[inline(always)]
    pub(super) fn run(&mut self, shape: &HeightFieldShape, visitor: &mut impl HeightFieldVisitor) {
        if shape.data.is_empty() {
            return;
        }
        let num_blocks = shape.sample_count / shape.block_size;
        let max_level = max_level(num_blocks as usize);
        let max_stride = (num_blocks + 1) >> 1;
        let mut block = Block::default();

        while self.len > 0 {
            let top = self.len - 1;
            let properties = self.stack[top % STACK_SIZE];
            let (x, y) = (properties & MASK_BITS_XY, (properties >> NUM_BITS_XY) & MASK_BITS_XY);
            let level = properties >> LEVEL_SHIFT;

            let mut num_children = 0;
            if level >= max_level {
                // Restored data with wrong ranges can lead outside of the field
                if x < num_blocks && y < num_blocks {
                    block.decode(shape, x, y, max_level);
                    block.visit_triangles(x * shape.block_size, y * shape.block_size, top, visitor);
                }
            } else {
                // At the most detailed level the number of blocks is not a power of 2
                let stride = (1_u32 << level).min(max_stride);
                if x < stride && y < stride {
                    let index = grid_offset(level) + (stride * y + x) as usize;
                    let cell_size = shape.block_size << (max_level - level - 1);
                    let bounds = node_bounds(shape, index, cell_size, x, y);
                    let children = visitor.visit_ranges(&bounds, top);
                    let base = ((level + 1) << LEVEL_SHIFT) + (y << (NUM_BITS_XY + 1)) + (x << 1);
                    let next_row = 1 << NUM_BITS_XY;
                    let of_child = [base, base + 1, base + next_row, base + next_row + 1];
                    for (i, &child) in children.as_slice().iter().enumerate() {
                        self.stack[(top + i) % STACK_SIZE] = of_child[usize::from(child % 4)];
                    }
                    num_children = children.as_slice().len();
                }
            }

            if visitor.should_abort() {
                return;
            }

            self.len = top + num_children;
            while self.len > 0 && !visitor.should_visit(self.len - 1) {
                self.len -= 1;
            }
        }
    }
}

/// The boxes of the 4 children of a node of a grid.
#[inline(always)]
fn node_bounds(shape: &HeightFieldShape, index: usize, cell_size: u32, x: u32, y: u32) -> AABox4 {
    let ranges = UVec4::load_int4(&shape.data.range_words(index));
    let (min, max) = (ranges.expand4_uint16_lo(), ranges.expand4_uint16_hi());
    let (min, max) = (min.to_float(), max.to_float());
    let (offset, scale) = (shape.offset, shape.scale);
    let along =
        |offset: f32, scale: f32, samples: UVec4| Vec4::replicate(offset) + Vec4::replicate(scale) * samples.to_float();
    let (offset_y, scale_y) = (Vec4::replicate(offset.get_y()), Vec4::replicate(scale.get_y()));
    // A child without collision has an inside out range, which a small scale can hide
    let inside_out = Vec4::greater(min, max);
    let min_y = Vec4::select(offset_y + scale_y * min, Vec4::replicate(LARGE_FLOAT), inside_out);
    let max_y = Vec4::select(offset_y + scale_y * max, Vec4::replicate(-LARGE_FLOAT), inside_out);

    let cell_size = UVec4::replicate(cell_size);
    let last = UVec4::replicate(shape.sample_count - 1);
    let (two_x, two_y) = (UVec4::replicate(2 * x), UVec4::replicate(2 * y));
    let min_x = along(offset.get_x(), scale.get_x(), cell_size * (two_x + UVec4::new(0, 1, 0, 1)));
    let max_x = along(offset.get_x(), scale.get_x(), UVec4::min(cell_size * (two_x + UVec4::new(1, 2, 1, 2)), last));
    let min_z = along(offset.get_z(), scale.get_z(), cell_size * (two_y + UVec4::new(0, 0, 1, 1)));
    let max_z = along(offset.get_z(), scale.get_z(), UVec4::min(cell_size * (two_y + UVec4::new(1, 1, 2, 2)), last));
    AABox4 { min: [min_x, min_y, min_z], max: [max_x, max_y, max_z] }
}

/// The decoded samples of a block.
struct Block {
    vertices: [Vec3; MAX_VERTICES],
    is_hole: [bool; MAX_VERTICES],
    size: usize,
    /// The squares in each direction: one less at the far border of the field.
    squares: [usize; 2],
}

impl Default for Block {
    #[inline(always)]
    fn default() -> Self {
        Self { vertices: [Vec3::zero(); MAX_VERTICES], is_hole: [true; MAX_VERTICES], size: 0, squares: [0; 2] }
    }
}

impl Block {
    #[inline(always)]
    fn decode(&mut self, shape: &HeightFieldShape, x: u32, y: u32, max_level: u32) {
        let size = shape.block_size as usize;
        let (block_x, block_y) = (x as usize, y as usize);
        let num_blocks = (shape.sample_count / shape.block_size) as usize;
        let has_next = [block_x + 1 < num_blocks, block_y + 1 < num_blocks];
        self.size = size;
        self.squares = has_next.map(|next| if next { size } else { size - 1 });
        let columns = size + usize::from(has_next[0]);
        let bits = u32::from(shape.bits_per_sample);

        // Of this block and of the one to the right, in the given row of blocks
        let scales = |block_y: usize| {
            let own = shape.block_offset_and_scale(block_x, block_y, max_level);
            let next = if has_next[0] { shape.block_offset_and_scale(block_x + 1, block_y, max_level) } else { own };
            (own, next)
        };
        let (mut own, mut next) = scales(block_y);
        for row in 0..size + usize::from(has_next[1]) {
            if row == size {
                (own, next) = scales(block_y + 1);
            }
            let sample_x = block_x * size;
            let sample_y = block_y * size + row;
            let z = sample_y as f32;
            shape.data.for_each_field(shape.sample_bit(sample_x, sample_y), bits, columns, |column, field| {
                let sample = field as u16 & shape.sample_mask;
                let (offset, scale) = if column < size { own } else { next };
                // 0.5 is added to the quantized value to reduce the error, see `quantize`
                let height = offset + (0.5 + f32::from(sample)) * scale;
                let i = (row * (size + 1) + column) % MAX_VERTICES;
                self.is_hole[i] = sample == shape.sample_mask;
                self.vertices[i] = shape.offset + shape.scale * Vec3::new((sample_x + column) as f32, height, z);
            });
        }
    }

    /// The block in 4 parts, which the visitor selects and orders, and their triangles.
    #[inline(always)]
    fn visit_triangles(&self, x: u32, y: u32, stack_top: usize, visitor: &mut impl HeightFieldVisitor) {
        let half = self.size >> 1;
        let rest = self.squares.map(|squares| squares - half);
        let parts =
            [([0, 0], [half, half]), ([half, 0], [rest[0], half]), ([0, half], [half, rest[1]]), ([half, half], rest)];
        let pitch = self.size + 1;

        let mut min = [Vec3::replicate(LARGE_FLOAT); 4];
        let mut max = [Vec3::replicate(-LARGE_FLOAT); 4];
        for (part, &([first_x, first_y], [num_x, num_y])) in parts.iter().enumerate() {
            for row in first_y..first_y + num_y + 1 {
                for i in row * pitch + first_x..row * pitch + first_x + num_x + 1 {
                    if !self.is_hole[i % MAX_VERTICES] {
                        min[part] = Vec3::min(min[part], self.vertices[i % MAX_VERTICES]);
                        max[part] = Vec3::max(max[part], self.vertices[i % MAX_VERTICES]);
                    }
                }
            }
        }
        let lanes = |v: [Vec3; 4]| [0, 1, 2].map(|i| Vec4::new(v[0][i], v[1][i], v[2][i], v[3][i]));
        let children = visitor.visit_ranges(&AABox4 { min: lanes(min), max: lanes(max) }, stack_top);

        let children = children.as_slice();
        for (result, &part) in children.iter().enumerate().rev() {
            if result + 1 < children.len() && !visitor.should_visit(stack_top + result) {
                continue;
            }
            let ([first_x, first_y], [num_x, num_y]) = parts[usize::from(part % 4)];
            for row in first_y..first_y + num_y {
                for column in first_x..first_x + num_x {
                    let i = row * pitch + column;
                    // Both triangles share the diagonal
                    let diagonal = (i + pitch + 1) % MAX_VERTICES;
                    if self.is_hole[i % MAX_VERTICES] || self.is_hole[diagonal] {
                        continue;
                    }
                    for triangle in 0..2 {
                        let third = (if triangle == 0 { i + pitch } else { i + 1 }) % MAX_VERTICES;
                        if self.is_hole[third] {
                            continue;
                        }
                        let [v0, v2, v3] = [i % MAX_VERTICES, diagonal, third].map(|i| self.vertices[i]);
                        let (v1, v2) = if triangle == 0 { (v3, v2) } else { (v2, v3) };
                        visitor.visit_triangle(x + column as u32, y + row as u32, triangle, v0, v1, v2);
                        if visitor.should_abort() {
                            return;
                        }
                    }
                }
            }
        }
    }
}
