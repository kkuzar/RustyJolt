// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Which thread does which part of the update of a soft body. C++: the atomics of `SoftBodyUpdateContext` and
//! `ParallelUpdate`. It has a file of its own for the model check in `tests/loom_soft_body.rs`.

use rustyjolt_core::sync::{AtomicU32, Ordering::*};
use std::ops::Range;

/// The number of vertices that a thread collides at once.
pub const VERTEX_COLLISION_BATCH: u32 = 64;

/// The result of [`States::advance`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EStatus {
    /// Other threads work on a part that must end first.
    NoWork,
    DidWork,
    Done,
}

/// The parts of an update. A function must not keep a lock when it returns: the threads that come after it take the
/// locks without waiting.
pub trait Work {
    /// Several threads at the same time, each with other vertices.
    fn collide_vertices(&self, vertices: Range<u32>);
    /// Several threads at the same time, each with another sensor. After all vertices.
    fn collide_sensor(&self, sensor: u32);
    /// One thread, after all collisions: starts the first iteration.
    fn start(&self);
    /// Several threads at the same time, each with another group.
    fn process_group(&self, group: u32, next_iteration: u32);
    /// One thread, after all parallel groups: the last group and the end of the iteration. Then it starts the next
    /// iteration, or ends the update.
    fn finish_iteration(&self, next_iteration: u32, is_last: bool);
}

// The states
const COLLIDE_VERTICES: u32 = 0;
const COLLIDE_SENSORS: u32 = 1;
const APPLY_CONSTRAINTS: u32 = 2;
const DONE: u32 = 3;

/// The progress of an update. The thread that ends the last part of a state starts the next one and returns
/// [`EStatus::DidWork`], so there is always a thread that knows of the new work.
pub struct States {
    num_vertices: u32,
    num_parallel_groups: u32,
    num_iterations: u32,
    num_sensors: AtomicU32,
    state: AtomicU32,
    next_vertex: AtomicU32,
    num_vertices_processed: AtomicU32,
    next_sensor: AtomicU32,
    num_sensors_processed: AtomicU32,
    next_iteration: AtomicU32,
    next_group: AtomicU32,
    num_groups_processed: AtomicU32,
}

impl States {
    pub fn new(num_vertices: u32, num_parallel_groups: u32, num_iterations: u32) -> Self {
        let zero = || AtomicU32::new(0);
        Self {
            num_vertices,
            num_parallel_groups,
            num_iterations,
            num_sensors: zero(),
            // Without vertices no thread would get work
            state: AtomicU32::new(if num_vertices == 0 { DONE } else { COLLIDE_VERTICES }),
            next_vertex: zero(),
            num_vertices_processed: zero(),
            next_sensor: zero(),
            num_sensors_processed: zero(),
            next_iteration: zero(),
            next_group: zero(),
            num_groups_processed: zero(),
        }
    }

    /// Before the first [`Self::advance`].
    pub fn set_num_sensors(&self, num_sensors: u32) {
        self.num_sensors.store(num_sensors, Relaxed);
    }

    /// Does a part of the work. C++: `ParallelUpdate`.
    pub fn advance(&self, work: &impl Work) -> EStatus {
        match self.state.load(Acquire) {
            COLLIDE_VERTICES => self.collide_vertices(work),
            COLLIDE_SENSORS => self.collide_sensors(work),
            APPLY_CONSTRAINTS => self.apply_constraints(work),
            _ => EStatus::Done,
        }
    }

    fn start(&self, work: &impl Work) {
        self.next_iteration.store(1, Relaxed);
        work.start();
        self.state.store(APPLY_CONSTRAINTS, Release);
    }

    fn collide_vertices(&self, work: &impl Work) -> EStatus {
        let end = self.num_vertices;
        // The load finds out if there is work without an expensive operation, and keeps the counter from an overflow
        if self.next_vertex.load(Relaxed) >= end {
            return EStatus::NoWork;
        }
        let begin = self.next_vertex.fetch_add(VERTEX_COLLISION_BATCH, Acquire);
        if begin >= end {
            return EStatus::NoWork;
        }
        let count = VERTEX_COLLISION_BATCH.min(end - begin);
        work.collide_vertices(begin..begin + count);
        // Only the last batch is smaller, so the sum reaches the end in the last thread, in any order of the batches
        if self.num_vertices_processed.fetch_add(VERTEX_COLLISION_BATCH, AcqRel) + count >= end {
            if self.num_sensors.load(Relaxed) == 0 {
                self.start(work);
            } else {
                self.state.store(COLLIDE_SENSORS, Release);
            }
        }
        EStatus::DidWork
    }

    fn collide_sensors(&self, work: &impl Work) -> EStatus {
        let end = self.num_sensors.load(Relaxed);
        if self.next_sensor.load(Relaxed) >= end {
            return EStatus::NoWork;
        }
        let sensor = self.next_sensor.fetch_add(1, Acquire);
        if sensor >= end {
            return EStatus::NoWork;
        }
        work.collide_sensor(sensor);
        if self.num_sensors_processed.fetch_add(1, AcqRel) + 1 >= end {
            self.start(work);
        }
        EStatus::DidWork
    }

    fn apply_constraints(&self, work: &impl Work) -> EStatus {
        let num_groups = self.num_parallel_groups;
        // Without parallel groups one thread gets "group 0" and does the whole iteration
        let end = num_groups.max(1);
        if self.next_group.load(Relaxed) >= end {
            return EStatus::NoWork;
        }
        let group = self.next_group.fetch_add(1, Acquire);
        if group >= end {
            return EStatus::NoWork;
        }
        let next_iteration = self.next_iteration.load(Relaxed);
        if num_groups > 0 {
            work.process_group(group, next_iteration);
            if self.num_groups_processed.fetch_add(1, AcqRel) + 1 < num_groups {
                return EStatus::DidWork;
            }
        }

        // From here on this thread is alone
        let is_last = next_iteration >= self.num_iterations;
        self.next_iteration.store(next_iteration + 1, Relaxed);
        work.finish_iteration(next_iteration, is_last);
        if is_last {
            self.state.store(DONE, Release);
            return EStatus::Done;
        }
        // `next_group` is the last: from then on the other threads take groups. C++ has a store. This thread must see its
        // own 0 in its next load, or the work is lost. Loom knows that only of an operation that also reads.
        self.num_groups_processed.store(0, Release);
        self.next_group.fetch_and(0, Release);
        EStatus::DidWork
    }
}
