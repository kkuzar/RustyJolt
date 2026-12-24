// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The positions and rod rotations of a soft body during an update.

use crate::soft_body::SoftBodyVertex;
use crate::soft_body::layout::CHUNK_SIZE;
use rustyjolt_core::sync::MutexGuard;
use rustyjolt_math::{Quat, Vec3, Vec4};

/// What one lock protects.
#[repr(align(64))]
pub(crate) struct Chunk {
    /// W has no meaning. With the inverse mass in it the compiler stores X, Y and Z in two parts, and then the next
    /// constraint waits long for its vector.
    pub positions: [Vec4; CHUNK_SIZE],
    pub inv_masses: [f32; CHUNK_SIZE],
    pub velocities: [Vec3; CHUNK_SIZE],
    pub previous_positions: [Vec3; CHUNK_SIZE],
    /// See [`Flat::has_velocity`].
    pub has_velocity: [bool; CHUNK_SIZE],
    /// The rotations of the rods in [`Layout::rods`](super::layout::Layout::rods).
    pub rods: Vec<Quat>,
}

impl Chunk {
    /// Without vertices: a slot that no vertex has stays 0.
    pub fn new(rods: Vec<Quat>) -> Self {
        Self {
            positions: [Vec4::zero(); _],
            inv_masses: [0.0; _],
            velocities: [Vec3::zero(); _],
            previous_positions: [Vec3::zero(); _],
            has_velocity: [true; _],
            rods,
        }
    }

    pub fn set_vertex(&mut self, address: u32, v: &SoftBodyVertex) {
        let slot = address as usize % CHUNK_SIZE;
        (self.positions[slot], self.inv_masses[slot]) = (v.position.into(), v.inv_mass);
        self.velocities[slot] = v.velocity;
    }

    /// The slots in their order.
    pub fn as_flat(&mut self) -> Flat<'_> {
        let Self { positions, inv_masses, velocities, previous_positions, has_velocity, rods } = self;
        Flat { positions, inv_masses, velocities, previous_positions, has_velocity, rods }
    }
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
    fn get_previous(&self, address: u32) -> Vec3;
    fn get_velocity(&self, address: u32) -> Vec3;
    /// Also marks that the vertex has its velocity.
    fn set_velocity(&mut self, address: u32, velocity: Vec3);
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
    fn get_previous(&self, address: u32) -> Vec3 {
        self.chunk.previous_positions[address as usize % CHUNK_SIZE]
    }

    #[inline(always)]
    fn get_velocity(&self, address: u32) -> Vec3 {
        self.chunk.velocities[address as usize % CHUNK_SIZE]
    }

    #[inline(always)]
    fn set_velocity(&mut self, address: u32, velocity: Vec3) {
        self.chunk.velocities[address as usize % CHUNK_SIZE] = velocity;
        self.chunk.has_velocity[address as usize % CHUNK_SIZE] = true;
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
    fn get_previous(&self, address: u32) -> Vec3 {
        self.chunks[(address >> 8) as usize].previous_positions[address as usize % CHUNK_SIZE]
    }

    #[inline(always)]
    fn get_velocity(&self, address: u32) -> Vec3 {
        self.chunks[(address >> 8) as usize].velocities[address as usize % CHUNK_SIZE]
    }

    #[inline(always)]
    fn set_velocity(&mut self, address: u32, velocity: Vec3) {
        let chunk = &mut *self.chunks[(address >> 8) as usize];
        chunk.velocities[address as usize % CHUNK_SIZE] = velocity;
        chunk.has_velocity[address as usize % CHUNK_SIZE] = true;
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
    pub velocities: &'a mut [Vec3],
    pub previous_positions: &'a mut [Vec3],
    /// If `velocities` has the velocity. If not, it still has that of the last iteration, and the new one comes from the
    /// two positions: see [`update_velocities`](super::solver::update_velocities).
    pub has_velocity: &'a mut [bool],
    pub rods: &'a mut [Quat],
}

impl Flat<'_> {
    pub fn reborrow(&mut self) -> Flat<'_> {
        let Self { positions, inv_masses, velocities, previous_positions, has_velocity, rods } = self;
        Flat { positions, inv_masses, velocities, previous_positions, has_velocity, rods }
    }
}

/// What a [`Flat`] refers to.
pub(crate) struct FlatStorage {
    pub positions: Vec<Vec4>,
    pub inv_masses: Vec<f32>,
    pub velocities: Vec<Vec3>,
    pub previous_positions: Vec<Vec3>,
    pub has_velocity: Vec<bool>,
    pub rods: Vec<Quat>,
}

impl FlatStorage {
    pub fn new(vertices: &[SoftBodyVertex], rods: Vec<Quat>) -> Self {
        Self {
            positions: vertices.iter().map(|v| v.position.into()).collect(),
            inv_masses: vertices.iter().map(|v| v.inv_mass).collect(),
            velocities: vertices.iter().map(|v| v.velocity).collect(),
            previous_positions: vec![Vec3::zero(); vertices.len()],
            has_velocity: vec![true; vertices.len()],
            rods,
        }
    }

    pub fn as_flat(&mut self) -> Flat<'_> {
        let Self { positions, inv_masses, velocities, previous_positions, has_velocity, rods } = self;
        Flat { positions, inv_masses, velocities, previous_positions, has_velocity, rods }
    }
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
    fn get_previous(&self, address: u32) -> Vec3 {
        self.previous_positions[address as usize]
    }

    #[inline(always)]
    fn get_velocity(&self, address: u32) -> Vec3 {
        self.velocities[address as usize]
    }

    #[inline(always)]
    fn set_velocity(&mut self, address: u32, velocity: Vec3) {
        self.velocities[address as usize] = velocity;
        self.has_velocity[address as usize] = true;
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
