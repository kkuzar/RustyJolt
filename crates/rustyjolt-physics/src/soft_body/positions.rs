// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The positions and rod rotations of a soft body during an update.

#![expect(dead_code)] // S4

use crate::soft_body::layout::CHUNK_SIZE;
use rustyjolt_core::sync::MutexGuard;
use rustyjolt_math::{Quat, Vec4};

/// What one lock protects.
#[repr(align(64))]
pub(crate) struct Chunk {
    /// X, Y, Z and the inverse mass.
    pub positions: [Vec4; CHUNK_SIZE],
    /// The rotations of the rods in [`Layout::rods`](super::layout::Layout::rods).
    pub rods: Vec<Quat>,
}

/// How the constraints reach the vertices and rods. `address` is in [`Layout::address`](super::layout::Layout::address),
/// and `rod` is the index of a stretch shear constraint.
pub(crate) trait Positions {
    fn get(&self, address: u32) -> Vec4;
    fn set(&mut self, address: u32, position: Vec4);
    fn get_rod(&self, rod: u32) -> Quat;
    fn set_rod(&mut self, rod: u32, rotation: Quat);
}

/// For a parallel group: the slot is `address & 255`.
pub(crate) struct OneChunk<'a> {
    pub chunk: &'a mut Chunk,
    pub first_rod: u32,
}

/// For the last group and the serial part: all chunks, locked.
pub(crate) struct AllChunks<'a> {
    pub chunks: Vec<MutexGuard<'a, Chunk>>,
    pub rods: &'a [std::ops::Range<u32>],
}

/// The vertices and rods in their own order, for one group and one thread. The address is the index of the vertex, so
/// the constraints must not use the address table.
pub(crate) struct Flat<'a> {
    pub positions: &'a mut [Vec4],
    pub rods: &'a mut [Quat],
}
