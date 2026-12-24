// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The positions and rod rotations of a soft body during an update.

use crate::soft_body::layout::CHUNK_SIZE;
use rustyjolt_core::sync::MutexGuard;
use rustyjolt_math::{Quat, Vec4};

/// What one lock protects.
#[repr(align(64))]
pub(crate) struct Chunk {
    /// W has no meaning. With the inverse mass in it the compiler stores X, Y and Z in two parts, and then the next
    /// constraint waits long for its vector.
    pub positions: [Vec4; CHUNK_SIZE],
    pub inv_masses: [f32; CHUNK_SIZE],
    /// The rotations of the rods in [`Layout::rods`](super::layout::Layout::rods).
    pub rods: Vec<Quat>,
}

/// How the constraints reach the vertices and rods. `address` is what [`Positions::address`] gives, and `rod` is the
/// index of a stretch shear constraint.
pub(crate) trait Positions {
    /// The address of a vertex, from [`Layout::address`](super::layout::Layout::address).
    #[inline(always)]
    fn address(table: &[u32], vertex: u32) -> u32 {
        table[vertex as usize]
    }

    fn get(&self, address: u32) -> Vec4;
    fn set(&mut self, address: u32, position: Vec4);
    fn get_inv_mass(&self, address: u32) -> f32;
    fn get_rod(&self, rod: u32) -> Quat;
    fn set_rod(&mut self, rod: u32, rotation: Quat);
}

/// For a parallel group: the slot is `address & 255`.
pub(crate) struct OneChunk<'a> {
    pub chunk: &'a mut Chunk,
    pub first_rod: u32,
}

impl Positions for OneChunk<'_> {
    #[inline(always)]
    fn get(&self, address: u32) -> Vec4 {
        self.chunk.positions[address as usize % CHUNK_SIZE]
    }

    #[inline(always)]
    fn set(&mut self, address: u32, position: Vec4) {
        self.chunk.positions[address as usize % CHUNK_SIZE] = position;
    }

    #[inline(always)]
    fn get_inv_mass(&self, address: u32) -> f32 {
        self.chunk.inv_masses[address as usize % CHUNK_SIZE]
    }

    #[inline(always)]
    fn get_rod(&self, rod: u32) -> Quat {
        self.chunk.rods[(rod - self.first_rod) as usize]
    }

    #[inline(always)]
    fn set_rod(&mut self, rod: u32, rotation: Quat) {
        self.chunk.rods[(rod - self.first_rod) as usize] = rotation;
    }
}

/// For the last group and the serial part: all chunks, locked.
///
/// The chunk of the last group has the rod states from the start of its range to the last state: new settings without
/// rods keep the old states, which `rods` does not have. C++ integrates those too.
pub(crate) struct AllChunks<'a> {
    pub chunks: Vec<MutexGuard<'a, Chunk>>,
    pub rods: &'a [std::ops::Range<u32>],
}

impl AllChunks<'_> {
    /// The chunk of a rod and the place in it.
    #[inline(always)]
    fn rod(&self, rod: u32) -> (usize, usize) {
        let chunk = self.rods.partition_point(|r| r.end <= rod).min(self.rods.len() - 1);
        (chunk, (rod - self.rods[chunk].start) as usize)
    }
}

impl Positions for AllChunks<'_> {
    #[inline(always)]
    fn get(&self, address: u32) -> Vec4 {
        self.chunks[(address >> 8) as usize].positions[address as usize % CHUNK_SIZE]
    }

    #[inline(always)]
    fn set(&mut self, address: u32, position: Vec4) {
        self.chunks[(address >> 8) as usize].positions[address as usize % CHUNK_SIZE] = position;
    }

    #[inline(always)]
    fn get_inv_mass(&self, address: u32) -> f32 {
        self.chunks[(address >> 8) as usize].inv_masses[address as usize % CHUNK_SIZE]
    }

    #[inline(always)]
    fn get_rod(&self, rod: u32) -> Quat {
        let (chunk, i) = self.rod(rod);
        self.chunks[chunk].rods[i]
    }

    #[inline(always)]
    fn set_rod(&mut self, rod: u32, rotation: Quat) {
        let (chunk, i) = self.rod(rod);
        self.chunks[chunk].rods[i] = rotation;
    }
}

/// The vertices and rods in their own order, for one group and one thread. The address is the index of the vertex, so
/// the constraints do not use the address table.
pub(crate) struct Flat<'a> {
    pub positions: &'a mut [Vec4],
    pub inv_masses: &'a [f32],
    pub rods: &'a mut [Quat],
}

impl Positions for Flat<'_> {
    #[inline(always)]
    fn address(_table: &[u32], vertex: u32) -> u32 {
        vertex
    }

    #[inline(always)]
    fn get(&self, address: u32) -> Vec4 {
        self.positions[address as usize]
    }

    #[inline(always)]
    fn set(&mut self, address: u32, position: Vec4) {
        self.positions[address as usize] = position;
    }

    #[inline(always)]
    fn get_inv_mass(&self, address: u32) -> f32 {
        self.inv_masses[address as usize]
    }

    #[inline(always)]
    fn get_rod(&self, rod: u32) -> Quat {
        self.rods[rod as usize]
    }

    #[inline(always)]
    fn set_rod(&mut self, rod: u32, rotation: Quat) {
        self.rods[rod as usize] = rotation;
    }
}
