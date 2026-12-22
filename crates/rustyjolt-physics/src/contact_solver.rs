// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables, dead_code)] // Step 0: remove it with the last `todo!()` of this file

//! Solves contacts. See the functions with `VelocityConstraints` and `PositionConstraints` in
//! `ContactConstraintManager.cpp`.

use crate::*;
use rustyjolt_core::sync::AtomicU32;

/// Solves the velocities of an island, or of a batch of a large island, on its own copy of velocities and impulses.
/// Keep it for the next island, to use its memory again.
///
/// Order: [`load`](Self::load), [`warm_start`](Self::warm_start), several times
/// [`solve_velocity`](Self::solve_velocity), then [`store_velocities`](Self::store_velocities). When other constraints
/// or batches change the same bodies, store after each function and call [`load_velocities`](Self::load_velocities)
/// before the next one.
#[derive(Default)]
pub struct ContactSolver {
    /// The handles of the contacts.
    contacts: Vec<u32>,
    /// For each contact the places of its bodies in `velocities`.
    places: Vec<[u32; 2]>,
    /// The bodies that the contacts change or read.
    bodies: Vec<u32>,
    velocities: Vec<[Quad; 2]>,
    lambdas: Vec<Lambdas>,
}

impl ContactSolver {
    /// Starts with these contacts, and copies the velocities of their bodies.
    pub fn load(&mut self, contacts: &Contacts, handles: &[AtomicU32], bodies: Bodies) {
        todo!()
    }

    /// Copies the velocities again.
    pub fn load_velocities(&mut self, bodies: Bodies) {
        todo!()
    }

    /// Writes the velocities of the dynamic bodies.
    pub fn store_velocities(&self, bodies: Bodies) {
        todo!()
    }

    /// Applies the impulses of the last step. C++ calls it `WarmStartVelocityConstraints`.
    pub fn warm_start(
        &mut self,
        contacts: &Contacts,
        bodies: Bodies,
        warm_start_impulse_ratio: f32,
        steps: Option<&mut CalculateSolverSteps>,
    ) {
        todo!()
    }

    /// One iteration. Returns true when an impulse was applied. C++ calls it `SolveVelocityConstraints`.
    pub fn solve_velocity(&mut self, contacts: &Contacts) -> bool {
        todo!()
    }

    /// The contacts.
    pub fn handles(&self) -> &[u32] {
        &self.contacts
    }

    /// The impulses, in the order of [`handles`](Self::handles).
    pub fn lambdas(&self) -> &[Lambdas] {
        &self.lambdas
    }
}

impl Contacts {
    /// Sorts the contacts of an island into an order that does not depend on the threads. C++ calls it `SortContacts`.
    pub fn sort(&self, handles: &[AtomicU32]) {
        todo!()
    }

    /// One iteration for the positions. Returns true when an impulse was applied. C++ calls it
    /// `SolvePositionConstraints`.
    pub fn solve_position(&self, handles: &[AtomicU32], bodies: Bodies, settings: &PhysicsSettings) -> bool {
        todo!()
    }
}
