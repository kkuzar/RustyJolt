// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::physics_lock::{EPhysicsLockTypes, LockScope, PhysicsLockContext};
use crate::*;
use rustyjolt_core::{
    quick_sort,
    sync::{AtomicU32, AtomicU64, Mutex, MutexGuard, Ordering::Relaxed},
};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::collections::BTreeMap;
use std::io::{Error, ErrorKind, Result};
use std::ops::{Deref, DerefMut};
use std::sync::PoisonError;

/// The number of a constraint in a [`PhysicsSystem`]. It is never used again.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct ConstraintId(u64);

struct Entry {
    id: ConstraintId,
    /// Finds a thread that uses this constraint twice.
    context: PhysicsLockContext,
    /// Step listeners and jobs change the constraint through `&self`. Two jobs never wait for one. `None` while a batch of
    /// a large island has it.
    constraint: Mutex<Option<Box<dyn Constraint>>>,
}

/// A locked constraint.
pub struct ConstraintGuard<'a>(MutexGuard<'a, Option<Box<dyn Constraint>>>);

const IN_BATCH: &str = "no one else uses the constraints of a batch";

impl Deref for ConstraintGuard<'_> {
    type Target = dyn Constraint;

    fn deref(&self) -> &Self::Target {
        &**self.0.as_ref().expect(IN_BATCH)
    }
}

impl DerefMut for ConstraintGuard<'_> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut **self.0.as_mut().expect(IN_BATCH)
    }
}

/// The constraints of a batch of a large island, with their places in the list. It has them from the first to the last
/// iteration of a phase, so that not every iteration locks them.
#[derive(Default)]
pub struct BatchConstraints(Vec<(u32, Box<dyn Constraint>)>);

impl BatchConstraints {
    /// The constraints.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = &mut dyn Constraint> {
        self.0.iter_mut().map(|(_, constraint)| &mut **constraint as &mut dyn Constraint)
    }
}

/// The constraints. The order is that of C++: the last one takes the place of one that is removed.
#[derive(Default)]
pub struct ConstraintList {
    constraints: Vec<Entry>,
    /// The place of each ID in `constraints`.
    places: BTreeMap<ConstraintId, u32>,
    /// That of the physics system.
    context: Option<PhysicsLockContext>,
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
        self.constraints.iter().map(|entry| entry.id)
    }

    /// One constraint, for a job.
    pub fn lock(&self, index: u32) -> ConstraintGuard<'_> {
        ConstraintGuard(self.constraints[index as usize].constraint.lock().unwrap_or_else(PoisonError::into_inner))
    }

    /// Moves constraints into a batch.
    pub fn take_batch(&self, constraints: &[AtomicU32], batch: &mut BatchConstraints) {
        debug_assert!(batch.0.is_empty());
        batch
            .0
            .extend(constraints.iter().map(|c| c.load(Relaxed)).map(|i| (i, self.lock(i).0.take().expect(IN_BATCH))));
    }

    /// Moves the constraints of a batch back.
    pub fn put_batch(&self, batch: &mut BatchConstraints) {
        batch.0.drain(..).for_each(|(i, constraint)| *self.lock(i).0 = Some(constraint));
    }

    /// Calls `f` with a constraint, `None` when it does not exist. Another thread waits until `f` ends, but `f` panics
    /// when it asks for the same constraint, or outside of a step for something else that the system locks. Two threads
    /// that both use two constraints must take them in the same order.
    pub fn with_constraint<R>(&self, id: ConstraintId, f: impl FnOnce(&mut dyn Constraint) -> R) -> Option<R> {
        let index = *self.places.get(&id)?;
        let context = self.constraints[index as usize].context;
        context.check("with_constraint for a constraint that this thread uses");
        let _constraint_scope = context.enter_step();
        let _system_scope = self.context.map(PhysicsLockContext::enter_step);
        Some(f(&mut *self.lock(index)))
    }

    /// Locks the constraints of an island that is not split, for all its iterations. No other job waits for them,
    /// because a constraint is in one island. Drop them before a callback of the user runs.
    pub fn lock_island(&self, constraints: &[AtomicU32]) -> Vec<ConstraintGuard<'_>> {
        constraints.iter().map(|c| self.lock(c.load(Relaxed))).collect()
    }

    /// The active constraints of a part of the list.
    pub fn get_active_constraints(&self, range: std::ops::Range<u32>, bodies: Bodies) -> Vec<u32> {
        range.filter(|&i| self.lock(i).is_active(bodies)).collect()
    }

    /// The links for [`IslandBuilder::finalize`], in the order of `active`. The step waits for it before it solves.
    pub fn build_islands(
        &self,
        active: &[u32],
        builder: &IslandBuilder,
        bodies: Bodies,
        active_bodies: &ActiveBodies,
    ) -> Vec<u32> {
        active.iter().map(|&i| self.lock(i).build_islands(builder, bodies, active_bodies)).collect()
    }

    /// Changes the indices of an island, which are places in `active`, into places in this list, and sorts them by
    /// priority and place.
    pub fn sort_constraints(&self, active: &[u32], constraints: &[AtomicU32]) {
        let mut sorted: Vec<(u32, u32)> = constraints
            .iter()
            .map(|c| active[c.load(Relaxed) as usize])
            .map(|index| (self.lock(index).base().constraint_priority, index))
            .collect();
        quick_sort(&mut sorted, |a, b| a < b);
        constraints.iter().zip(sorted).for_each(|(c, (_, index))| c.store(index, Relaxed));
    }

    /// See [`Constraint::setup_velocity_constraint`].
    pub fn setup_velocity_constraints(&self, active: &[u32], bodies: Bodies, delta_time: f32) {
        active.iter().for_each(|&i| self.lock(i).setup_velocity_constraint(bodies, delta_time));
    }

    /// See [`Constraint::warm_start_velocity_constraint`].
    pub fn warm_start_velocity_constraints(
        &self,
        constraints: &[AtomicU32],
        bodies: Bodies,
        warm_start_impulse_ratio: f32,
        mut steps: Option<&mut CalculateSolverSteps>,
    ) {
        for c in constraints {
            let mut constraint = self.lock(c.load(Relaxed));
            if let Some(steps) = &mut steps {
                steps.add_constraint(constraint.base());
            }
            constraint.warm_start_velocity_constraint(bodies, warm_start_impulse_ratio);
        }
    }

    /// See [`Constraint::solve_velocity_constraint`].
    pub fn solve_velocity_constraints(&self, constraints: &[AtomicU32], bodies: Bodies, delta_time: f32) -> bool {
        constraints.iter().fold(false, |applied, c| {
            self.lock(c.load(Relaxed)).solve_velocity_constraint(bodies, delta_time) | applied
        })
    }

    /// See [`Constraint::solve_position_constraint`].
    pub fn solve_position_constraints(
        &self,
        constraints: &[AtomicU32],
        bodies: Bodies,
        delta_time: f32,
        baumgarte: f32,
    ) -> bool {
        constraints.iter().fold(false, |applied, c| {
            self.lock(c.load(Relaxed)).solve_position_constraint(bodies, delta_time, baumgarte) | applied
        })
    }

    /// See [`Constraint::build_island_splits`].
    pub fn build_island_split(&self, constraint: u32, bodies: Bodies, masks: &SplitMasks) -> u32 {
        self.lock(constraint).build_island_splits(bodies, masks)
    }

    /// Forgets the impulses of all constraints, after a panic in a step.
    pub fn reset_warm_start(&self) {
        (0..self.len()).for_each(|i| self.lock(i).reset_warm_start());
    }
}

/// All constraints with their lock.
pub struct ConstraintManager {
    context: PhysicsLockContext,
    list: Mutex<ConstraintList>,
    next_id: AtomicU64,
}

impl ConstraintManager {
    /// Without constraints.
    pub fn new(context: PhysicsLockContext) -> Self {
        let list = ConstraintList { context: Some(context), ..Default::default() };
        Self { context, list: Mutex::new(list), next_id: AtomicU64::new(0) }
    }

    fn lock(&self, function: &str) -> (MutexGuard<'_, ConstraintList>, LockScope) {
        self.context.check(function);
        let scope = self.context.lock(EPhysicsLockTypes::ConstraintsList);
        (self.list.lock().unwrap_or_else(PoisonError::into_inner), scope)
    }

    /// Adds constraints at the end of the list. Panics when one has the same body twice.
    pub fn add(&self, constraints: Vec<Box<dyn Constraint>>) -> Vec<ConstraintId> {
        for constraint in constraints.iter().filter_map(|constraint| constraint.as_two_body_constraint()) {
            let id = constraint.get_body1();
            assert!(id.is_invalid() || id != constraint.get_body2(), "a constraint has body {id:?} twice");
        }
        let (mut list, _scope) = self.lock("PhysicsSystem::add_constraints");
        let add = |constraint| {
            let id = ConstraintId(self.next_id.fetch_add(1, Relaxed));
            let place = list.len();
            list.places.insert(id, place);
            let context = PhysicsLockContext::unique();
            list.constraints.push(Entry { id, context, constraint: Mutex::new(Some(constraint)) });
            id
        };
        constraints.into_iter().map(add).collect()
    }

    /// Takes constraints out, `None` for one that does not exist.
    pub fn remove(&self, ids: &[ConstraintId]) -> Vec<Option<Box<dyn Constraint>>> {
        let (mut list, _scope) = self.lock("PhysicsSystem::remove_constraints");
        let remove = |id| {
            let place = list.places.remove(id)?;
            let removed = list.constraints.swap_remove(place as usize);
            if let Some(moved) = list.constraints.get(place as usize).map(|entry| entry.id) {
                list.places.insert(moved, place);
            }
            removed.constraint.into_inner().unwrap_or_else(PoisonError::into_inner)
        };
        ids.iter().map(remove).collect()
    }

    /// All constraints in the order of the list.
    pub fn get_constraints(&self) -> Vec<ConstraintId> {
        self.lock("PhysicsSystem::get_constraints").0.ids().collect()
    }

    /// The number of constraints.
    pub fn get_num_constraints(&self) -> u32 {
        self.lock("PhysicsSystem::get_num_constraints").0.len()
    }

    /// Locks the list. A step takes the list out with `mem::take` and puts it back. C++ calls it `LockAllConstraints`.
    ///
    /// The order of the locks is only checked here: the caller has no [`LockScope`] for the time after it.
    pub fn lock_all(&self) -> MutexGuard<'_, ConstraintList> {
        self.lock("PhysicsSystem::with_constraint").0
    }

    /// Saves the state of the constraints with their places in the list.
    pub fn save_state(&self, stream: &mut StateRecorder, filter: Option<&dyn StateRecorderFilter>) -> Result<()> {
        let (list, _scope) = self.lock("PhysicsSystem::save_state");
        let should_save = |i: &u32| filter.is_none_or(|filter| filter.should_save_constraint(&*list.lock(*i)));
        let places: Vec<u32> = (0..list.len()).filter(should_save).collect();
        (places.len() as u32).save_binary_state(stream)?;
        places.into_iter().try_for_each(|i| {
            i.save_binary_state(stream)?;
            list.lock(i).save_state(stream)
        })
    }

    /// Restores the constraints that were saved. `Err` when one does not exist; those before it are then restored.
    pub fn restore_state(&self, stream: &mut StateRecorder) -> Result<()> {
        let (list, _scope) = self.lock("PhysicsSystem::restore_state");
        // While validating, the stream gives an error for another number or place than the current one
        let mut num_constraints = list.len();
        num_constraints.restore_binary_state(&mut StreamIn::without_factory(stream))?;
        for i in 0..num_constraints {
            let mut place = i;
            place.restore_binary_state(&mut StreamIn::without_factory(stream))?;
            if place >= list.len() {
                return Err(Error::new(ErrorKind::InvalidData, "The state has a constraint that does not exist"));
            }
            list.lock(place).restore_state(stream)?;
        }
        Ok(())
    }
}
