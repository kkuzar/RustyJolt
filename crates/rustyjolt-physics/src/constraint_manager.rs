// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables, dead_code)] // Step 0: remove it with the last `todo!()` of this file

use crate::physics_lock::PhysicsLockContext;
use crate::*;
use rustyjolt_core::sync::{AtomicU32, Mutex, MutexGuard};
use std::io::Result;

/// The number of a constraint in a [`PhysicsSystem`]. It is never used again.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct ConstraintId(u64);

/// The constraints. The order is that of C++: the last one takes the place of one that is removed.
#[derive(Default)]
pub struct ConstraintList {
    /// Each has a lock, because step listeners and jobs change it through `&self`. Two jobs never wait for one.
    constraints: Vec<(ConstraintId, Mutex<Box<dyn Constraint>>)>,
    /// The place of each ID in `constraints`.
    places: std::collections::BTreeMap<ConstraintId, u32>,
}

/// The functions of a step. A constraint is known by its place in the list. C++ has them in `ConstraintManager`.
impl ConstraintList {
    /// The number of constraints.
    pub fn len(&self) -> u32 {
        self.constraints.len() as u32
    }

    /// If there are no constraints.
    pub fn is_empty(&self) -> bool {
        self.constraints.is_empty()
    }

    /// The IDs in the order of the list.
    pub fn ids(&self) -> impl Iterator<Item = ConstraintId> {
        self.constraints.iter().map(|(id, _)| *id)
    }

    /// One constraint.
    pub fn lock(&self, index: u32) -> MutexGuard<'_, Box<dyn Constraint>> {
        todo!()
    }

    /// Calls `f` with a constraint, `None` when it does not exist.
    pub fn with_constraint<R>(&self, id: ConstraintId, f: impl FnOnce(&mut dyn Constraint) -> R) -> Option<R> {
        todo!()
    }

    /// The active constraints of a part of the list.
    pub fn get_active_constraints(&self, range: std::ops::Range<u32>, bodies: Bodies) -> Vec<u32> {
        todo!()
    }

    /// The links for [`IslandBuilder::finalize`], in the order of `active`. The step waits for it before it solves.
    pub fn build_islands(
        &self,
        active: &[u32],
        builder: &IslandBuilder,
        bodies: Bodies,
        active_bodies: &ActiveBodies,
    ) -> Vec<u32> {
        todo!()
    }

    /// Changes the indices of an island, which are places in `active`, into places in this list, and sorts them by
    /// priority and place.
    pub fn sort_constraints(&self, active: &[u32], constraints: &[AtomicU32]) {
        todo!()
    }

    /// See [`Constraint::setup_velocity_constraint`].
    pub fn setup_velocity_constraints(&self, active: &[u32], bodies: Bodies, delta_time: f32) {
        todo!()
    }

    /// See [`Constraint::warm_start_velocity_constraint`].
    pub fn warm_start_velocity_constraints(
        &self,
        constraints: &[AtomicU32],
        bodies: Bodies,
        warm_start_impulse_ratio: f32,
        steps: Option<&mut CalculateSolverSteps>,
    ) {
        todo!()
    }

    /// See [`Constraint::solve_velocity_constraint`].
    pub fn solve_velocity_constraints(&self, constraints: &[AtomicU32], bodies: Bodies, delta_time: f32) -> bool {
        todo!()
    }

    /// See [`Constraint::solve_position_constraint`].
    pub fn solve_position_constraints(
        &self,
        constraints: &[AtomicU32],
        bodies: Bodies,
        delta_time: f32,
        baumgarte: f32,
    ) -> bool {
        todo!()
    }

    /// See [`Constraint::build_island_splits`].
    pub fn build_island_split(&self, constraint: u32, bodies: Bodies, masks: &SplitMasks) -> u32 {
        todo!()
    }

    /// Forgets the impulses of all constraints, after a panic in a step.
    pub fn reset_warm_start(&self) {
        todo!()
    }
}

/// All constraints with their lock.
pub struct ConstraintManager {
    context: PhysicsLockContext,
    list: Mutex<ConstraintList>,
    next_id: rustyjolt_core::sync::AtomicU64,
}

impl ConstraintManager {
    /// Without constraints.
    pub fn new(context: PhysicsLockContext) -> Self {
        todo!()
    }

    /// Adds constraints.
    pub fn add(&self, constraints: Vec<Box<dyn Constraint>>) -> Vec<ConstraintId> {
        todo!()
    }

    /// Takes constraints out, `None` for one that does not exist.
    pub fn remove(&self, ids: &[ConstraintId]) -> Vec<Option<Box<dyn Constraint>>> {
        todo!()
    }

    /// All constraints.
    pub fn get_constraints(&self) -> Vec<ConstraintId> {
        todo!()
    }

    /// The number of constraints.
    pub fn get_num_constraints(&self) -> u32 {
        todo!()
    }

    /// Locks the list. A step takes the list out with `mem::take` and puts it back. C++ calls it `LockAllConstraints`.
    pub fn lock_all(&self) -> MutexGuard<'_, ConstraintList> {
        todo!()
    }

    /// Saves the state of the constraints.
    pub fn save_state(&self, stream: &mut StateRecorder, filter: Option<&dyn StateRecorderFilter>) -> Result<()> {
        todo!()
    }

    /// Restores the constraints that were saved. `Err` when one does not exist.
    pub fn restore_state(&self, stream: &mut StateRecorder) -> Result<()> {
        todo!()
    }
}
