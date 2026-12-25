// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::Islands;
use rustyjolt_core::sync::{
    AtomicU32, AtomicU64,
    Ordering::{AcqRel, Acquire, Relaxed, Release},
};

const NUM_SPLITS: usize = 32;
/// The items of this split may share bodies, so one thread takes them all.
const NON_PARALLEL_SPLIT: usize = NUM_SPLITS - 1;
/// An island with fewer contacts and constraints is not split.
const LARGE_ISLAND_THRESHOLD: usize = 128;
/// A split with fewer items goes to the non-parallel split.
const SPLIT_COMBINE_THRESHOLD: u32 = 32;
/// The iteration has 16 bits in the status.
const MAX_ITERATIONS: u32 = 0xffff;

// The status of a split island: bits 48 to 63 are the iteration, 32 to 47 the split, 0 to 31 the next item.
const ITERATION_SHIFT: u32 = 48;
const SPLIT_SHIFT: u32 = 32;
const NOT_STARTED: u64 = 0xffff_ffff;

/// Assigns the contacts and constraints of large islands to groups (splits) in which no two items share a dynamic body,
/// so that several threads can solve them.
///
/// See "High-Performance Physical Simulations on Next-Generation Architecture with Many Cores" by Chen et al.
// `proofs/lean/LargeIslandSplitter.lean` is a model of this code: change both.
pub struct LargeIslandSplitter {
    masks: SplitMasks,
    /// Indices of contacts and constraints, ordered by island and split.
    indices: Box<[AtomicU32]>,
    /// The first islands of [`Islands`], with the same index: the largest islands go first.
    islands: Vec<SplitIsland>,
    batch_size: u32,
    max_batches: u32,
}

/// For each active body the splits that it is in.
pub struct SplitMasks(Box<[AtomicU32]>);

/// Relaxed fields are published by `status`.
struct SplitIsland {
    first_item: u32,
    first_batch: u32,
    splits: [Split; NUM_SPLITS],
    num_splits: AtomicU32,
    num_iterations: AtomicU32,
    num_position_steps: AtomicU32,
    num_on_contact_solved_callbacks: AtomicU32,
    status: AtomicU64,
    items_processed: AtomicU32,
}

/// Places in `LargeIslandSplitter::indices`: first the contacts, then the constraints.
struct Split {
    contacts: AtomicU32,
    constraints: AtomicU32,
    end: AtomicU32,
    first_batch: AtomicU32,
}

/// Work for one thread. Solve the constraints before the contacts.
pub struct SplitBatch<'a> {
    /// The index of the island in [`Islands`].
    pub island: u32,
    /// A number below [`LargeIslandSplitter::max_batches`]. It is the same in every iteration.
    pub batch: u32,
    /// In the velocity phase, iteration 0 is the warm start.
    pub iteration: u32,
    /// C++ returns this from `MarkBatchProcessed`.
    pub is_last_iteration: bool,
    /// Indices of constraints.
    pub constraints: &'a [AtomicU32],
    /// Indices of contacts.
    pub contacts: &'a [AtomicU32],
    split: usize,
}

/// The result of [`LargeIslandSplitter::fetch_next_batch`] (C++ `EStatus`).
pub enum Fetch<'a> {
    /// Solve this, then call [`LargeIslandSplitter::mark_batch_processed`].
    Batch(SplitBatch<'a>),
    /// Work can come later.
    Waiting,
    /// There will be no more work.
    Done,
}

impl SplitMasks {
    /// Finds the first split without the two bodies and adds them. A body is its index in the list of active bodies, or
    /// `None` if it is not active or not dynamic. The bodies must be in the island that this thread splits.
    pub fn assign_split(&self, body1: Option<u32>, body2: Option<u32>) -> u32 {
        debug_assert!(body1.is_some() || body2.is_some());
        let masks = [body1, body2].map(|b| b.map(|b| &self.0[b as usize]));
        let used = masks.iter().flatten().fold(0, |used, mask| used | mask.load(Relaxed));
        let split = (!used).trailing_zeros().min(NON_PARALLEL_SPLIT as u32);
        for mask in masks.iter().flatten() {
            mask.store(mask.load(Relaxed) | 1 << split, Relaxed);
        }
        split
    }

    /// Adds the body to the split that one thread solves.
    pub fn assign_to_non_parallel_split(&self, body: Option<u32>) -> u32 {
        if let Some(body) = body {
            let mask = &self.0[body as usize];
            mask.store(mask.load(Relaxed) | 1 << NON_PARALLEL_SPLIT, Relaxed);
        }
        NON_PARALLEL_SPLIT as u32
    }
}

impl Split {
    fn num_constraints(&self) -> u32 {
        self.end.load(Relaxed) - self.constraints.load(Relaxed)
    }

    fn num_items(&self) -> u32 {
        self.end.load(Relaxed) - self.contacts.load(Relaxed)
    }
}

/// The iteration, the split and the next item.
fn unpack(status: u64) -> (u32, usize, u32) {
    ((status >> ITERATION_SHIFT) as u32, (status >> SPLIT_SHIFT) as usize & 0xffff, status as u32)
}

impl SplitIsland {
    fn new(first_item: u32, first_batch: u32) -> Self {
        let zero = || AtomicU32::new(0);
        Self {
            first_item,
            first_batch,
            splits: std::array::from_fn(|_| Split {
                contacts: zero(),
                constraints: zero(),
                end: zero(),
                first_batch: zero(),
            }),
            num_splits: zero(),
            num_iterations: zero(),
            num_position_steps: zero(),
            num_on_contact_solved_callbacks: zero(),
            status: AtomicU64::new(NOT_STARTED),
            items_processed: zero(),
        }
    }

    fn start_first_batch(&self) {
        let split = if self.num_splits.load(Relaxed) > 0 { 0 } else { NON_PARALLEL_SPLIT };
        self.status.store((split as u64) << SPLIT_SHIFT, Release);
    }

    fn fetch_next_batch<'a>(&'a self, island: u32, indices: &'a [AtomicU32], batch_size: u32) -> Fetch<'a> {
        let no_batch = |status| {
            let (iteration, split, item) = unpack(status);
            if iteration >= self.num_iterations.load(Relaxed) {
                return Some(Fetch::Done);
            }
            // The non-parallel split is one batch for the thread that gets item 0
            let end = if split == NON_PARALLEL_SPLIT { 1 } else { self.splits[split].num_items() };
            (item >= end).then_some(Fetch::Waiting)
        };

        // First only read: this is cheaper, and the item cannot overflow while others wait for the last batch
        let status = self.status.load(Acquire);
        if status == NOT_STARTED {
            return Fetch::Waiting;
        }
        if let Some(result) = no_batch(status) {
            return result;
        }
        let status = self.status.fetch_add(batch_size.into(), Acquire);
        if let Some(result) = no_batch(status) {
            return result;
        }

        // The items of a split are first the constraints, then the contacts
        let (iteration, split_index, begin) = unpack(status);
        let split = &self.splits[split_index];
        let (num_items, num_constraints) = (split.num_items(), split.num_constraints());
        let end = if split_index == NON_PARALLEL_SPLIT { num_items } else { num_items.min(begin + batch_size) };
        let constraint = |item: u32| (split.constraints.load(Relaxed) + item.min(num_constraints)) as usize;
        let contact = |item: u32| (split.contacts.load(Relaxed) + item.saturating_sub(num_constraints)) as usize;
        Fetch::Batch(SplitBatch {
            island,
            batch: split.first_batch.load(Relaxed) + begin / batch_size,
            iteration,
            is_last_iteration: iteration == self.num_iterations.load(Relaxed) - 1,
            constraints: &indices[constraint(begin)..constraint(end)],
            contacts: &indices[contact(begin)..contact(end)],
            split: split_index,
        })
    }

    fn mark_batch_processed(&self, batch: SplitBatch) -> bool {
        let (mut iteration, mut split) = (batch.iteration, batch.split);
        let num_items = self.splits[split].num_items();
        let num_iterations = self.num_iterations.load(Relaxed);

        let num_processed = (batch.constraints.len() + batch.contacts.len()) as u32;
        debug_assert!(num_processed > 0);
        let total = self.items_processed.fetch_add(num_processed, AcqRel) + num_processed;
        debug_assert!(total <= num_items);
        if total >= num_items {
            self.items_processed.store(0, Release);

            // Go to the next split that is not empty
            loop {
                if split == NON_PARALLEL_SPLIT {
                    split = 0;
                    iteration += 1;
                } else {
                    split += 1;
                }
                if split >= self.num_splits.load(Relaxed) as usize {
                    split = NON_PARALLEL_SPLIT;
                }
                if iteration >= num_iterations || self.splits[split].num_items() > 0 {
                    break;
                }
            }
            self.status.store(u64::from(iteration) << ITERATION_SHIFT | (split as u64) << SPLIT_SHIFT, Release);
        }
        iteration >= num_iterations
    }
}

impl LargeIslandSplitter {
    /// Reserves space for the large islands (C++ `Prepare`). A parallel batch has up to `batch_size` items, in C++ 16.
    /// The size does not change the results, because the items of a parallel split have no common dynamic body.
    pub fn new(islands: &Islands, num_active_bodies: u32, batch_size: u32) -> Self {
        profile!("LargeIslandSplitter::Prepare");
        assert!(batch_size > 0);
        let (mut num_items, mut max_batches) = (0, 0);
        let mut large = Vec::new();
        for size in (0..islands.len()).map(|i| islands.contacts(i).len() + islands.constraints(i).len()) {
            if size < LARGE_ISLAND_THRESHOLD {
                break; // The islands after this one are not larger
            }
            large.push(SplitIsland::new(num_items, max_batches));
            num_items += size as u32;
            // Each split can have one batch that is not full, and each parallel split has 32 or more items
            max_batches += size as u32 / batch_size + size as u32 / SPLIT_COMBINE_THRESHOLD + 2;
        }
        let num_masks = if large.is_empty() { 0 } else { num_active_bodies };
        let zeros = |n| (0..n).map(|_| AtomicU32::new(0)).collect();
        Self { masks: SplitMasks(zeros(num_masks)), indices: zeros(num_items), islands: large, batch_size, max_batches }
    }

    /// Whether the island must be solved in batches, after [`Self::split_island`].
    pub fn is_large_island(&self, island: u32) -> bool {
        (island as usize) < self.islands.len()
    }

    /// Assigns the items for [`Self::split_island`] to splits.
    pub fn masks(&self) -> &SplitMasks {
        &self.masks
    }

    /// More than the highest [`SplitBatch::batch`].
    pub fn max_batches(&self) -> u32 {
        self.max_batches
    }

    /// Makes the batches of a large island and lets other threads take them. `contacts` and `constraints` are all items
    /// of the island in the order in which they are solved, each with its split from [`Self::masks`]: first assign all
    /// contacts, then all constraints. The last three arguments are the results of `CalculateSolverSteps`.
    /// More than 65535 iterations count as 65535 (in C++ the island would never end).
    pub fn split_island(
        &self,
        island: u32,
        contacts: &[(u32, u32)],
        constraints: &[(u32, u32)],
        num_velocity_steps: u32,
        num_position_steps: u32,
        num_on_contact_solved_callbacks: u32,
    ) {
        let island = &self.islands[island as usize];
        let kinds = [contacts, constraints];
        let mut counts = [[0; 2]; NUM_SPLITS];
        for (kind, items) in kinds.into_iter().enumerate() {
            items.iter().for_each(|&(_, split)| counts[split as usize][kind] += 1);
        }

        // Small splits become a part of the non-parallel split, the others get the next free number
        let mut remap = [NON_PARALLEL_SPLIT; NUM_SPLITS];
        let mut next = [[0; 2]; NUM_SPLITS];
        let (mut num_splits, mut begin, mut batch) = (0, island.first_item, island.first_batch);
        for s in 0..NUM_SPLITS {
            let [num_contacts, num_constraints] = counts[s];
            if s < NON_PARALLEL_SPLIT {
                if num_contacts + num_constraints < SPLIT_COMBINE_THRESHOLD {
                    counts[NON_PARALLEL_SPLIT][0] += num_contacts;
                    counts[NON_PARALLEL_SPLIT][1] += num_constraints;
                    continue;
                }
                remap[s] = num_splits;
                num_splits += 1;
            }
            let split = &island.splits[remap[s]];
            let end = begin + num_contacts + num_constraints;
            next[remap[s]] = [begin, begin + num_contacts];
            split.contacts.store(begin, Relaxed);
            split.constraints.store(begin + num_contacts, Relaxed);
            split.end.store(end, Relaxed);
            split.first_batch.store(batch, Relaxed);
            batch += (end - begin).div_ceil(self.batch_size);
            begin = end;
        }
        for (kind, items) in kinds.into_iter().enumerate() {
            for &(item, split) in items {
                let at = &mut next[remap[split as usize]][kind];
                self.indices[*at as usize].store(item, Relaxed);
                *at += 1;
            }
        }

        island.num_splits.store(num_splits as u32, Relaxed);
        // Iteration 0 is the warm start
        island.num_iterations.store(num_velocity_steps.min(MAX_ITERATIONS - 1) + 1, Relaxed);
        island.num_position_steps.store(num_position_steps.min(MAX_ITERATIONS), Relaxed);
        island.num_on_contact_solved_callbacks.store(num_on_contact_solved_callbacks, Relaxed);
        island.start_first_batch();
    }

    /// For one thread and an island without constraints: all contacts in the order of the batches, and how often to solve
    /// them. This phase of the island is then done.
    pub fn take_all_contacts(&self, island: u32) -> (&[AtomicU32], u32) {
        let island = &self.islands[island as usize];
        let num_iterations = island.num_iterations.load(Relaxed);
        island.status.store(u64::from(num_iterations) << ITERATION_SHIFT, Relaxed);
        let last = &island.splits[NON_PARALLEL_SPLIT];
        debug_assert_eq!(last.num_constraints(), 0);
        (&self.indices[island.first_item as usize..last.end.load(Relaxed) as usize], num_iterations)
    }

    /// Takes the next batch. Does not wait: on [`Fetch::Waiting`] the caller does other work or yields.
    pub fn fetch_next_batch(&self) -> Fetch<'_> {
        let mut result = Fetch::Done;
        for (i, island) in (0..).zip(&self.islands) {
            match island.fetch_next_batch(i, &self.indices, self.batch_size) {
                Fetch::Done => {}
                Fetch::Waiting => result = Fetch::Waiting,
                batch => return batch,
            }
        }
        result
    }

    /// Lets the other threads continue after a batch. Returns true for the final batch of the island in this phase.
    #[must_use]
    pub fn mark_batch_processed(&self, batch: SplitBatch) -> bool {
        self.islands[batch.island as usize].mark_batch_processed(batch)
    }

    /// How many contacts of the island need a call of `ContactListener::on_contact_solved`.
    pub fn num_on_contact_solved_callbacks(&self, island: u32) -> u32 {
        self.islands[island as usize].num_on_contact_solved_callbacks.load(Relaxed)
    }

    /// Starts all batches again, now with the number of position steps as the number of iterations.
    pub fn prepare_for_solve_positions(&self) {
        for island in &self.islands {
            island.num_iterations.store(island.num_position_steps.load(Relaxed), Relaxed);
            island.start_first_batch();
        }
    }

    /// The status word of a large island (C++ `Splits::mStatus`), for tests.
    pub fn status(&self, island: u32) -> u64 {
        self.islands[island as usize].status.load(Relaxed)
    }
}
